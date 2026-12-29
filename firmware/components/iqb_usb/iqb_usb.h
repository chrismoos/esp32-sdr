/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IQB_USB_H_
#define IQB_USB_H_

#include <stddef.h>
#include <stdint.h>

/* Received bytes are never dropped. When the buffer is full, the hardware refuses packets until there is room, and the
 * host waits. */

/* Sizes are powers of two. The interrupt is served on the calling core. */
void iqb_usb_init(uint32_t receive_bytes, uint32_t send_bytes);
/* Moves the data that waits to be sent into a larger buffer in internal memory. */
void iqb_usb_enlarge_send(uint8_t *data, uint32_t bytes);
/* One task reads and one task writes. Neither call waits. */
size_t iqb_usb_read(uint8_t *data, size_t bytes);
size_t iqb_usb_send_room(void);
/* Everything but replies has to leave this much room, because a reply that does not fit is lost. */
#define IQB_USB_REPLY_ROOM 256U
/* bytes is at most iqb_usb_send_room(). */
void iqb_usb_send(const uint8_t *data, size_t bytes);

#endif
