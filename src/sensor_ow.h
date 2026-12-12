/********************************************************************************************************
 * @file    sensor_ow.h
 *
 * @brief   1-wire DS18B20/MY18E20 external temperature probe driver (PoC: n=1, Skip-ROM).
 *          Bus pin shares the reset-button GPIO (open-drain, 10K pull-up).
 *
 *******************************************************************************************************/
#ifndef _SENSOR_OW_H_
#define _SENSOR_OW_H_

#ifndef USE_SENSOR_OW
#define USE_SENSOR_OW		0
#endif

#if USE_SENSOR_OW

/* DS18B20 ROM/function commands */
#define OW_CMD_READ_ROM		0x33
#define OW_CMD_SKIP_ROM		0xCC
#define OW_CMD_CONVERT_T	0x44
#define OW_CMD_READ_SCRATCHPAD	0xBE

/* 1-wire timing (DS18B20 datasheet, standard speed) in system ticks (16 MHz: 1 tick = 1/16 us) */
#define OW_T_RESET_LOW_TICKS	(480 * 16) /* master drive low 480..960 us */
#define OW_T_PRESENCE_WAIT_TICKS	(70 * 16) /* wait into the 60..240 us presence pulse */
#define OW_T_PRESENCE_SAMPLE_TICKS	(410 * 16) /* rest of the reset slot before release */
#define OW_T_SLOT_TICKS		(70 * 16) /* write/read slot total: 60..120 us */
#define OW_T_RECOVERY_TICKS	(5 * 16) /* recovery between slots, min 1 us */
#define OW_T_WRITE1_LOW_TICKS	(8 * 16) /* write "1": low < 15 us (DS18B20 samples at 15..60 us) */
#define OW_T_READ_SAMPLE_TICKS	(8 * 16) /* read: sample close to slot start, < 15 us after release */

typedef enum {
	OW_ST_IDLE = 0,		// next task call: presence check + start conversion
	OW_ST_CONVERT		// conversion started, next task call: read scratchpad
} ow_state_t;

typedef struct {
	u32 rom_id; // low 32 bits of the 64-bit ROM ID (debug aid)
	s16 temp;	// x 0.01 C, 0x8000 = -3276.8 C = invalid
	u8 state;	// ow_state_t
	u8 seen;	// =1 after first successful presence pulse
	u8 err_cnt;	// consecutive read failures
	u8 present;	// last cycle presence result
} sensor_ow_t;

extern sensor_ow_t sensor_ow;

void ow_task(void); // call once per measurement cycle

#endif // USE_SENSOR_OW
#endif // _SENSOR_OW_H_
