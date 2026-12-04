Replay360 Wi-Fi transfers for ZuluSCSI Blaster
==============================================

This branch is the official ZuluSCSI firmware **v2026.11.24** plus one feature: Wi-Fi transfers for
[Replay360](https://github.com/dasaint80/Instant-Replay-360-Media-App), a tool that adds audio cuts to a
360 Systems Instant Replay whose SCSI drive has been replaced by a ZuluSCSI Blaster.

It needs a Blaster with the optional **RM2 Wi-Fi module** (the startup log says `RM2 found`).

What it adds
------------

- A small TCP/IP stack (lwIP, already part of the Pico SDK) on top of the RM2's raw Ethernet frames,
  with DHCP or a static address, and mDNS (`replay360.local`).
- An HTTP server on port 80:
  - `GET /r360/info`
  - `GET /r360/read?s=<sector>&n=<count>` (read-only access to the disk image)
  - `PUT /r360/patch` and `DELETE /r360/patch`
- **Patches are applied at the next power-on, before the image is opened for SCSI**, so the host never
  sees its disk change underneath it. The expected contents of every sector the PC based its change on
  are checked first. If the host changed any of them, the patch is rejected and nothing is written. A
  patch interrupted by a power loss is completed on the next boot.

Protocol and design: [docs/wifi-transfer.md](https://github.com/dasaint80/Instant-Replay-360-Media-App/blob/main/docs/wifi-transfer.md)

Changes against upstream
------------------------

- `src/ZuluSCSI_r360.h`, `src/ZuluSCSI_r360.cpp`: new
- `src/ZuluSCSI.cpp`: apply a pending patch before `findHDDImages()`; start Wi-Fi when
  `[WiFiTransfer] Enable = 1`; poll the server in the main loop
- `lib/ZuluSCSI_platform_RP2MCU/ZuluSCSI_platform_network.cpp`: hand received frames and link state to it
- `src/ZuluSCSI_config.h`: `FIRMWARE_NAME_PREFIX` can be overridden
- `platformio.ini`: new environment `ZuluSCSI_Blaster_Replay360`. To make room for the network stack it
  shrinks the DaynaPORT receive queue (40 → 4 packets) and the logic-sniffer buffer (32 → 2 blocks).
  RAM is 96.9% used, compared with 97.2% for the stock Blaster build.

The update file prefix stays `ZuluSCSI_Blaster`, so an official `ZuluSCSI_Blaster_*.bin` copied to the SD
card always puts the stock firmware back.

Build
-----

    pio run -e ZuluSCSI_Blaster_Replay360

The output is `.pio/build/ZuluSCSI_Blaster_Replay360/firmware.bin`. To install, rename it to
`ZuluSCSI_Blaster_Replay360_<date>.bin`, copy it to the root of the SD card, and power-cycle.

zuluscsi.ini
------------

```ini
[SCSI]
WiFiSSID = "your 2.4 GHz network"
WiFiPassword = "your password"

[WiFiTransfer]
Enable = 1
Image = HD1_512.hda
TransferKey = "a long random string"   ; recommended: required in the X-R360-Key header
; Hostname = replay360
; StaticIP = 192.168.1.50
; Netmask = 255.255.255.0
; Gateway = 192.168.1.1
```

License: GPL v3, the same as ZuluSCSI. Tested on a ZuluSCSI Blaster (Rev 2026, RM2 fitted) in a
360 Systems DR-552 running firmware 2.035.
