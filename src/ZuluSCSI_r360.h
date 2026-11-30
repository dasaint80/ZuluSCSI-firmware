/**
 * Replay360 Wi-Fi transfers for ZuluSCSI Blaster
 *
 * A PC (Replay360) reads sectors of a disk image over HTTP and uploads a "patch"
 * file. The patch is stored on the SD card and applied at the next power-on,
 * before the image is presented on the SCSI bus, so the host (a 360 Systems
 * Instant Replay, which caches its file system in RAM) never sees the disk
 * change underneath it. See docs/wifi-transfer.md in the Replay360 repository.
 *
 * ZuluSCSI(TM) firmware is licensed under the GPL version 3 or any later version.
 */
#pragma once

#ifdef ZULUSCSI_R360_WIFI
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// [WiFiTransfer] Enable = 1 in zuluscsi.ini
bool r360_enabled();

// Apply R360PTCH.BIN to the image if present. Call after the SD card is
// mounted and BEFORE the images are opened for SCSI.
void r360_apply_pending_patch();

// Start the TCP/IP stack + HTTP server. Call once Wi-Fi is initialized.
void r360_wifi_start();

// Run lwIP timers and any deferred HTTP work. Call from the main loop.
void r360_poll();

// Ethernet frame received from the Wi-Fi chip. Returns true if consumed.
bool r360_handle_rx(const uint8_t *buf, size_t len);

// Wi-Fi link state changes
void r360_link(bool up);

#ifdef __cplusplus
}
#endif
#endif // ZULUSCSI_R360_WIFI
