/* SPDX-License-Identifier: Apache-2.0 */
#include "iqb_usb.h"

#include <stdbool.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_intr_alloc.h"
#include "freertos/FreeRTOS.h"
#include "hal/usb_serial_jtag_ll.h"
#include "soc/interrupts.h"

#define PACKET_BYTES 64U

struct ring {
	uint8_t *data;
	uint32_t size, in, out;
};
static struct ring received, queued;
static bool last_packet_full;
/* The interrupt enable register is changed by the interrupt and by tasks on both cores. */
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static IRAM_ATTR uint32_t held(const struct ring *r)
{
	return __atomic_load_n(&r->in, __ATOMIC_ACQUIRE) - __atomic_load_n(&r->out, __ATOMIC_ACQUIRE);
}

/* A lower bound of the bytes in the packet. Both counters of the hardware may include its CRC. */
static IRAM_ATTR uint32_t packet_bytes(void)
{
	const typeof(USB_SERIAL_JTAG.out_ep1_st) st = {.val = USB_SERIAL_JTAG.out_ep1_st.val};
	const uint32_t written = st.out_ep1_wr_addr < 2U ? 0 : st.out_ep1_wr_addr - 2U;
	const uint32_t counted = st.out_ep1_rec_data_cnt < written ? st.out_ep1_rec_data_cnt : written;

	return counted < PACKET_BYTES ? counted : PACKET_BYTES;
}

/* The host's next packet is refused until this one is read, so no register is read more often than needed. */
static IRAM_ATTR void take_packet(void)
{
	uint8_t *const data = received.data;
	const uint32_t mask = received.size - 1U;
	uint32_t in = received.in, n = 0, known;

	/* Left pending, so that the interrupt repeats as soon as it is enabled. */
	if (received.size - held(&received) < PACKET_BYTES) {
		usb_serial_jtag_ll_disable_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
		return;
	}
	usb_serial_jtag_ll_clr_intsts_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
	known = usb_serial_jtag_ll_rxfifo_data_available() ? packet_bytes() : 0;
	for (; n < known; n++) data[in++ & mask] = (uint8_t)USB_SERIAL_JTAG.ep1.rdwr_byte;
	for (; n < PACKET_BYTES && usb_serial_jtag_ll_rxfifo_data_available(); n++) {
		data[in++ & mask] = (uint8_t)USB_SERIAL_JTAG.ep1.rdwr_byte;
	}
	__atomic_store_n(&received.in, in, __ATOMIC_RELEASE);
}

static IRAM_ATTR void send_packet(void)
{
	uint32_t out = queued.out, count = held(&queued), n = 0;

	/* Left pending, because the hardware does not report the empty buffer again when data is queued later. */
	if (count == 0 && !last_packet_full) {
		usb_serial_jtag_ll_disable_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY);
		return;
	}
	usb_serial_jtag_ll_clr_intsts_mask(USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY);
	if (!usb_serial_jtag_ll_txfifo_writable()) return;
	/* The host waits for more after a full packet, so an empty one ends the transfer when nothing is queued. */
	while (n < count && n < PACKET_BYTES && usb_serial_jtag_ll_txfifo_writable()) {
		USB_SERIAL_JTAG.ep1.rdwr_byte = queued.data[(out + n++) & (queued.size - 1U)];
	}
	usb_serial_jtag_ll_txfifo_flush();
	last_packet_full = n == PACKET_BYTES;
	__atomic_store_n(&queued.out, out + n, __ATOMIC_RELEASE);
}

static IRAM_ATTR void on_interrupt(void *arg)
{
	(void)arg;
	portENTER_CRITICAL_ISR(&lock);
	{
		const uint32_t status = usb_serial_jtag_ll_get_intsts_mask();

		if (status & USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT) take_packet();
		if (status & USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY) send_packet();
	}
	portEXIT_CRITICAL_ISR(&lock);
}

static IRAM_ATTR void enable(uint32_t mask)
{
	portENTER_CRITICAL(&lock);
	usb_serial_jtag_ll_ena_intr_mask(mask);
	portEXIT_CRITICAL(&lock);
}

static void ring_init(struct ring *r, uint32_t bytes)
{
	configASSERT((bytes & (bytes - 1U)) == 0 && bytes >= 2U * PACKET_BYTES);
	*r = (struct ring){.data = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), .size = bytes};
	configASSERT(r->data);
}

void iqb_usb_init(uint32_t receive_bytes, uint32_t send_bytes)
{
	ring_init(&received, receive_bytes);
	ring_init(&queued, send_bytes);
	usb_serial_jtag_ll_disable_intr_mask(UINT32_MAX);
	ESP_ERROR_CHECK(esp_intr_alloc(ETS_USB_SERIAL_JTAG_INTR_SOURCE, ESP_INTR_FLAG_IRAM, on_interrupt, NULL, NULL));
	enable(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
}

void iqb_usb_enlarge_send(uint8_t *data, uint32_t bytes)
{
	uint8_t *const old = queued.data;

	configASSERT((bytes & (bytes - 1U)) == 0 && bytes >= queued.size);
	portENTER_CRITICAL(&lock);
	for (uint32_t at = queued.out; at != queued.in; at++) data[at & (bytes - 1U)] = old[at & (queued.size - 1U)];
	queued.data = data;
	queued.size = bytes;
	portEXIT_CRITICAL(&lock);
	heap_caps_free(old);
}

IRAM_ATTR size_t iqb_usb_read(uint8_t *data, size_t bytes)
{
	const uint32_t at = received.out & (received.size - 1U), have = held(&received);
	uint32_t first;

	if (bytes > have) bytes = have;
	if (bytes == 0) return 0;
	first = received.size - at < bytes ? received.size - at : (uint32_t)bytes;
	memcpy(data, received.data + at, first);
	memcpy(data + first, received.data, bytes - first);
	__atomic_store_n(&received.out, received.out + (uint32_t)bytes, __ATOMIC_RELEASE);
	enable(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
	return bytes;
}

IRAM_ATTR size_t iqb_usb_send_room(void)
{
	return queued.size - held(&queued);
}

IRAM_ATTR void iqb_usb_send(const uint8_t *data, size_t bytes)
{
	const uint32_t at = queued.in & (queued.size - 1U);
	const uint32_t first = queued.size - at < bytes ? queued.size - at : (uint32_t)bytes;

	memcpy(queued.data + at, data, first);
	memcpy(queued.data, data + first, bytes - first);
	__atomic_store_n(&queued.in, queued.in + (uint32_t)bytes, __ATOMIC_RELEASE);
	enable(USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY);
}
