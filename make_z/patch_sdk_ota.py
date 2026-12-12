#!/usr/bin/env python3
"""Build-time patch of the vendored Zigbee SDK: accept an OTA image whose file
version equals the running one.

The SDK ships inside tools/SDK_z.zip and `make install` unpacks it into SDK_z/,
so edits made directly to SDK_z/zigbee/ota/ota.c are lost whenever the tree is
recreated. This script applies the change idempotently and fails loudly if the
upstream text ever changes, so a future SDK refresh cannot silently bring the
rejection back.

The check stays guarded by OTA_ACCEPT_SAME_FILE_VERSION, which the makefile
defines on the compiler command line. With the flag at 0 the SDK behaves as
upstream; the repository builds with the flag at 1.
"""

import pathlib
import sys

MARKER = b"OTA_ACCEPT_SAME_FILE_VERSION"

ORIGINAL = (
    b"        if (pQueryNextImageRsp->fileVer == g_otaCtx.pOtaPreamble->fileVer) {\r\n"
    b"            return ZCL_STA_SUCCESS;\r\n"
    b"        }\r\n"
)

PATCHED = (
    b"#ifndef OTA_ACCEPT_SAME_FILE_VERSION\r\n"
    b"#define OTA_ACCEPT_SAME_FILE_VERSION 0\r\n"
    b"#endif\r\n"
    b"        if (!OTA_ACCEPT_SAME_FILE_VERSION &&\r\n"
    b"            pQueryNextImageRsp->fileVer == g_otaCtx.pOtaPreamble->fileVer) {\r\n"
    b"            return ZCL_STA_SUCCESS;\r\n"
    b"        }\r\n"
)


def main():
    sdk = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else "SDK_z")
    src = sdk / "zigbee" / "ota" / "ota.c"
    data = src.read_bytes()

    if MARKER in data:
        print(f"{src}: already patched")
        return 0

    if data.count(ORIGINAL) != 1:
        print(
            f"{src}: expected the upstream version check exactly once, found "
            f"{data.count(ORIGINAL)}; review the patch before building",
            file=sys.stderr,
        )
        return 1

    src.write_bytes(data.replace(ORIGINAL, PATCHED, 1))
    print(f"{src}: patched for same-version OTA")
    return 0


if __name__ == "__main__":
    sys.exit(main())
