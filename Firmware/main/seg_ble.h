#pragma once
/* Blind (no-ACK) streaming of each classified window's raw ECG segment to the
 * phone over BLE. Only used when SEGMENT_OUTPUT_BLE = 1 (see config.h).
 *
 * Characteristic 7b6e0003-6f4b-4a52-9f3d-2a7c5e8b1000 (notify). One segment =
 * START, DATA x N, END, each a separate notification. All little-endian.
 *
 * Every packet starts with a 5-byte header:
 *   [0]    type     0x10 START, 0x12 DATA, 0x13 END
 *   [1..2] seg_id   u16, window number (low 16 bits)
 *   [3..4] pkt_idx  u16, 0 for START, then 1, 2, ... (a gap = lost packet)
 *
 * START payload (49 bytes):
 *   window_number u32 | code u8 (0x00 no AF, 0x01 possible AF, 0x02 inconclusive)
 *   flags u8 (bit0 quality valid, bit1 SVM skipped: too many interpolated RR,
 *             bit2 motion_g valid)
 *   svm_score f32 (NaN if not run) | threshold f32 | features 5 x f32
 *   (nRMSSD, nSDNN, Shannon, SampEn, pNN50) | fs_hz u16 | uv_per_count f32
 *   n_samples u32 | interp_count u8 | motion_g f32 (NaN if no IMU)
 * DATA payload:
 *   first_sample u16 (index of this packet's first sample in the segment)
 *   samples: int24 raw MAX30003 counts, (MTU - 3 - 7) / 3 per packet (79 at MTU 247)
 * END payload (10 bytes):
 *   n_packets u16 (total incl. START and END) | n_samples u32
 *   crc32 u32 (standard CRC-32 = zlib / java.util.zip.CRC32) over all sample bytes
 *
 * The phone discards a segment if pkt_idx skips, seg_id changes before END,
 * or the CRC doesn't match. The phone must request a large MTU (247); below
 * SEG_BLE_MIN_MTU the segment is not sent. */
#include <stdint.h>
#include "esp_err.h"
#include "classifier.h"

#define SEG_PKT_START 0x10
#define SEG_PKT_DATA  0x12
#define SEG_PKT_END   0x13

#define SEG_BLE_MIN_MTU      64      /* START (54 bytes) must fit in one notification */
#define SEG_BLE_TIMEOUT_MS   5000    /* give up on a segment that takes longer than this */

/* Send the ECG behind this window. Blocks the caller until done (~0.5-2 s at
 * MTU 247). Returns ESP_ERR_INVALID_STATE if no phone is subscribed. */
esp_err_t seg_ble_send(const classification_result_t *r, float svm_threshold);
