/********************************************************************************************************
 * @file    sensor_ow.c
 *
 * @brief   Bit-banged 1-wire master for a single DS18B20/MY18E20 probe on the reset-button pin.
 *
 *          Reuses the open-drain idiom from patch_z_sdk/i2c_drv.c soft-I2C:
 *          output-enable off releases the line (external/10K pull-up = "1"),
 *          output-enable on drives it low ("0"); input stays enabled for gpio_read().
 *          Every bus transaction runs with interrupts disabled, same as the soft-I2C driver,
 *          so Zigbee stack interrupts cannot corrupt the 60..120 us time slots.
 *
 *          PoC scope (drop 1): presence detection, Skip-ROM conversion start, scratchpad read.
 *          Without a probe wired: presence fails -> EP2 temperature stays 0x8000 (invalid).
 *          PD3 shortened to GND during the cycle: presence "succeeds", CRC fails ->
 *          exercises the sensor-dropped path.
 *
 *******************************************************************************************************/
#include "tl_common.h"
#include "app_main.h"
#include "sensor_ow.h"

#if USE_SENSOR_OW

#include "chip_8258/register.h"
#include "chip_8258/irq.h"

sensor_ow_t sensor_ow = {
	.rom_id = 0,
	.temp = -32768, // 0x8000 = invalid
	.state = OW_ST_IDLE,
	.seen = 0,
	.err_cnt = 0,
	.present = 0,
};

/* ---- low-level pin helpers (open drain, pull-up makes high) ---- */

#define ow_drive_low()	gpio_set_output_en(OW_PIN, 1)
#define ow_release()	gpio_set_output_en(OW_PIN, 0)
#define ow_read()		gpio_read(OW_PIN)

static inline void ow_wait_ticks(u32 ticks) {
	u32 t = reg_system_tick;
	while((u32)(reg_system_tick - t) < ticks) {
	}
}

/* Bus is idle-high through the pull-up; make sure it reads 1 before starting. */
static void ow_bus_init(void) {
	ow_release();
	sleep_us(5);
}

/* Reset pulse + presence detect. Returns 0 if a slave answered. */
static int ow_reset(void) {
	u8 irq = irq_disable();
	int ret = 1; // no presence by default
	ow_drive_low();
	ow_wait_ticks(OW_T_RESET_LOW_TICKS); // 480 us reset low
	ow_release();
	ow_wait_ticks(OW_T_PRESENCE_WAIT_TICKS); // 70 us: inside presence window
	if(!ow_read()) // slave pulls low = present
		ret = 0;
	ow_wait_ticks(OW_T_PRESENCE_SAMPLE_TICKS); // rest of the 480 us slot
	irq_restore(irq);
	return ret;
}

/* Write one byte, LSB first. */
static void ow_write_byte(u8 b) {
	for(int i = 0; i < 8; i++) {
		u8 irq = irq_disable();
		ow_drive_low();
		if(b & 1) {
			ow_wait_ticks(OW_T_WRITE1_LOW_TICKS); // short low = "1"
			ow_release();
			ow_wait_ticks(OW_T_SLOT_TICKS - OW_T_WRITE1_LOW_TICKS);
		} else {
			ow_wait_ticks(OW_T_SLOT_TICKS - OW_T_RECOVERY_TICKS); // long low = "0"
			ow_release();
			ow_wait_ticks(OW_T_RECOVERY_TICKS);
		}
		irq_restore(irq);
		b >>= 1;
	}
}

/* Read one byte, LSB first. */
static u8 ow_read_byte(void) {
	u8 b = 0;
	for(int i = 0; i < 8; i++) {
		u8 irq = irq_disable();
		ow_drive_low();
		ow_wait_ticks(OW_T_READ_SAMPLE_TICKS); // master low < 15 us
		ow_release();
		ow_wait_ticks(2 * 16); // let the line settle before sampling
		b >>= 1;
		if(ow_read())
			b |= 0x80;
		ow_wait_ticks(OW_T_SLOT_TICKS - OW_T_READ_SAMPLE_TICKS - 2 * 16);
		irq_restore(irq);
	}
	return b;
}

/* Dallas/Maxim 1-wire CRC-8 (reflected poly 0x8C). */
static void ow_crc8(u8 *crc, u8 data) {
	for(int i = 0; i < 8; i++) {
		u8 mix = (*crc ^ data) & 0x01;
		*crc >>= 1;
		if(mix)
			*crc ^= 0x8C;
		data >>= 1;
	}
}

/* Read the 64-bit ROM ID of the single slave. Returns 0 on CRC ok. */
static int ow_read_rom(u32 *id_lo) {
	u8 buf[8];
	if(ow_reset())
		return 1;
	ow_write_byte(OW_CMD_READ_ROM);
	for(int i = 0; i < 8; i++)
		buf[i] = ow_read_byte();
	u8 crc = 0;
	for(int i = 0; i < 7; i++)
		ow_crc8(&crc, buf[i]);
	if(crc != buf[7])
		return 2;
	*id_lo = buf[0] | (buf[1] << 8) | (buf[2] << 16) | (buf[3] << 24);
	return 0;
}

/* Start a temperature conversion (Skip ROM: single slave on the bus). */
static int ow_start_convert(void) {
	if(ow_reset())
		return 1;
	ow_write_byte(OW_CMD_SKIP_ROM);
	ow_write_byte(OW_CMD_CONVERT_T);
	return 0;
}

/* Read the scratchpad (9 bytes: 2 temp, 2 TH/TL, 3 config/reserved, 1 CRC). */
static int ow_read_scratchpad(u8 buf[9]) {
	if(ow_reset())
		return 1;
	ow_write_byte(OW_CMD_SKIP_ROM);
	ow_write_byte(OW_CMD_READ_SCRATCHPAD);
	for(int i = 0; i < 9; i++)
		buf[i] = ow_read_byte();
	u8 crc = 0;
	for(int i = 0; i < 8; i++)
		ow_crc8(&crc, buf[i]);
	if(crc != buf[8])
		return 2;
	/* A shorted or floating line reads all 0x00 and the CRC of zeros matches,
	 * so reject the impossible case: no real DS18B20 has an all-zero scratchpad. */
	{
		u8 or_all = 0;
		for(int i = 0; i < 9; i++)
			or_all |= buf[i];
		if(!or_all)
			return 3;
	}
	return 0;
}

/* Publish result to the EP2 attribute + arm reporting. */
static void ow_publish(s16 t_x100) {
	sensor_ow.temp = t_x100;
	g_zcl_owTempAttrs.measuredValue = t_x100;
	g_sensorAppCtx.reportFlg = FLG_CHECK_REPORT;
}

/* Invalidate the EP2 attribute and arm one report of the invalid value. */
static void ow_publish_invalid(void) {
	sensor_ow.temp = -32768; // 0x8000
	g_zcl_owTempAttrs.measuredValue = -32768;
	g_sensorAppCtx.reportFlg = FLG_CHECK_REPORT;
}

/*
 * Called once per measurement cycle (same cadence as the on-board sensor).
 * Split across cycles: start conversion in cycle N (few ms of bus time),
 * read the result in cycle N+1 (conversion takes max 750 ms, cycle is 10 s).
 */
void ow_task(void) {
	u8 buf[9];
	g_sensorAppCtx.owBusy = 1;
	ow_bus_init();
	switch(sensor_ow.state) {
	case OW_ST_IDLE:
		if(!ow_start_convert()) {
			sensor_ow.present = 1;
			if(!sensor_ow.seen) {
				sensor_ow.seen = 1;
				ow_read_rom(&sensor_ow.rom_id); // debug aid, ignore errors
			}
			sensor_ow.state = OW_ST_CONVERT;
		} else {
			sensor_ow.present = 0;
			if(sensor_ow.seen) {
				// was working, now gone: report invalid once
				if(sensor_ow.err_cnt < 2)
					sensor_ow.err_cnt++;
				if(sensor_ow.err_cnt >= 2)
					ow_publish_invalid();
				else
					sensor_ow.state = OW_ST_IDLE; // one retry cycle
			}
			// never seen: stay 0x8000, not reported
		}
		break;
	case OW_ST_CONVERT:
		if(!ow_read_scratchpad(buf)) {
			s16 raw = (s16)(buf[0] | (buf[1] << 8)); // signed, 1/16 C steps
			ow_publish((s16)((s32)raw * 100 / 16)); // x 0.01 C
			sensor_ow.err_cnt = 0;
		} else {
			if(sensor_ow.err_cnt < 2)
				sensor_ow.err_cnt++;
			if(sensor_ow.err_cnt >= 2)
				ow_publish_invalid();
		}
		sensor_ow.state = OW_ST_IDLE;
		break;
	default:
		sensor_ow.state = OW_ST_IDLE;
		break;
	}
	ow_release();
	g_sensorAppCtx.owBusy = 0;
}

#endif // USE_SENSOR_OW
