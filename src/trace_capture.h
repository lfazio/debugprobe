/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2026 Laurent Fazio
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#ifndef TRACE_CAPTURE_H_
#define TRACE_CAPTURE_H_

/*
 * Parallel trace port capture: a CoreSight TPIU DDR port of 1, 2 or 4 bits (TRACECLK,
 * TRACEDATA[width-1:0]) sampled by a PIO state machine on both clock edges into a RAM ring,
 * read over its own USB interface while the debugger keeps the CMSIS-DAP interface.
 *
 * The port has no TRACECTL pin, so the TPIU must run in continuous mode: idle time, the target
 * halted included, is filled with synchronisation patterns. Two modes:
 *   - raw: every sample is kept, the ring holds the last RING_BYTES of the port (a few ms):
 *     calibration (sample delay, edge, idle pattern) and diagnostics;
 *   - squash: the sampler first waits for the idle word (half syncs FF 7F FF 7F, or full
 *     syncs FF FF FF 7F, as the host found them), so that its words line up with the TPIU's;
 *     a second state machine then drops every idle word. A word of trace never equals the
 *     idle word (it would hold an even byte 0xFF: trace ID 0x7F, reserved), and the idle word
 *     carries no data. The ring keeps the last RING_BYTES of trace, however long the target
 *     stays halted. Syncs within the trace (half syncs between any two halfwords, full syncs
 *     between frames) are left for the host to remove.
 *
 * USB protocol: class requests to the trace interface (bmRequestType 0xA1 IN, 0x21 OUT;
 * wIndex = interface number). TinyUSB hands vendor-type requests to tud_vendor_control_xfer_cb
 * whatever their recipient, and class requests to the driver of the interface; the interface
 * being vendor-specific, its class requests are its own.
 *   TRACE_REQ_INFO   IN  32 bytes: struct trace_info
 *   TRACE_REQ_START  OUT 8 bytes: struct trace_start; the ring starts empty
 *   TRACE_REQ_STOP   OUT no data: freeze the ring
 *   TRACE_REQ_STATUS IN  32 bytes: struct trace_status
 *   TRACE_REQ_READ   OUT 8 bytes (offset, length; little endian): send that part of the frozen
 *                    ring, offset counted from the oldest byte, on the bulk IN endpoint
 * Samples are packed least significant first: with 4 bits, the first in bits 3:0 of a byte, the
 * second in bits 7:4. In squash mode, the first sample of each TPIU byte is one taken after the
 * `first_edge` edge of TRACECLK, and the ring holds the TPIU bytes themselves.
 */

#include <stdbool.h>
#include <stdint.h>

#include "tusb.h"
#include "device/usbd_pvt.h"

#define TRACE_INTERFACE_SUBCLASS 0x54   /* 'T' */
#define TRACE_INTERFACE_PROTOCOL 0x01

#define TRACE_REQ_INFO   0x01
#define TRACE_REQ_START  0x02
#define TRACE_REQ_STOP   0x03
#define TRACE_REQ_STATUS 0x04
#define TRACE_REQ_READ   0x05

#define TRACE_MAGIC 0x50435254u     /* "TRCP" */
#define TRACE_PROTOCOL_VERSION 1

enum trace_state { TRACE_IDLE = 0, TRACE_RUNNING = 1, TRACE_FROZEN = 2 };
enum trace_mode { TRACE_MODE_RAW = 0, TRACE_MODE_SQUASH = 1 };

#define TRACE_IDLE_WORD 0x7FFFFFFFu     /* full sync FF FF FF 7F, first sample in bits 3:0 */

struct __attribute__((packed)) trace_start {
    uint8_t mode;               /* enum trace_mode */
    uint8_t delay;              /* PIO cycles waited after each edge before sampling, 0-31 */
    uint8_t first_edge;         /* squash: 1 = bytes start on the rising edge, 0 = falling */
    uint8_t width;              /* port width: 1, 2 or 4 bits (0: 4) */
    uint32_t idle_word;         /* squash: the idle word as captured (TRACE_IDLE_WORD) */
};

struct __attribute__((packed)) trace_info {
    uint32_t magic;
    uint16_t version;
    uint8_t clk_pin;
    uint8_t data_pin;
    uint8_t width;              /* data pins (widest port) */
    uint8_t reserved[3];
    uint32_t ring_bytes;
    uint32_t sys_clk_hz;        /* the PIO samples at this rate */
    uint8_t pad[12];
};

struct __attribute__((packed)) trace_status {
    uint8_t state;              /* enum trace_state */
    uint8_t overflow;           /* the PIO FIFO filled up: samples were lost */
    uint8_t clk_toggling;       /* TRACECLK seen moving when the status was read */
    uint8_t delay;
    uint32_t pins;              /* GPIO levels when the status was read */
    uint64_t total_bytes;       /* written since the start, wraps included */
    uint32_t ring_bytes;
    uint32_t oldest;            /* ring offset of the oldest valid byte */
    uint32_t valid;             /* valid bytes in the ring */
    uint8_t mode;               /* enum trace_mode */
    uint8_t aligned;            /* squash: the idle word was found, words line up */
    uint8_t first_edge;
    uint8_t width;
};

#define TUD_TRACE_DESC_LEN (9 + 7)
#define TUD_TRACE_DESCRIPTOR(_itfnum, _stridx, _epin, _epsize) \
    9, TUSB_DESC_INTERFACE, _itfnum, 0, 1, TUSB_CLASS_VENDOR_SPECIFIC, \
    TRACE_INTERFACE_SUBCLASS, TRACE_INTERFACE_PROTOCOL, _stridx, \
    7, TUSB_DESC_ENDPOINT, _epin, TUSB_XFER_BULK, U16_TO_U8S_LE(_epsize), 0

void trace_capture_init(void);

/* USB class driver of the trace interface (returned by usbd_app_driver_get_cb) */
void trace_capture_usb_init(void);
bool trace_capture_usb_deinit(void);
void trace_capture_usb_reset(uint8_t rhport);
uint16_t trace_capture_usb_open(uint8_t rhport, tusb_desc_interface_t const *itf_desc, uint16_t max_len);
bool trace_capture_usb_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request);
bool trace_capture_usb_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes);

static usbd_class_driver_t const trace_capture_driver = {
#if CFG_TUSB_DEBUG >= 2
    .name = "TRACE CAPTURE",
#endif
    .init = trace_capture_usb_init,
    .deinit = trace_capture_usb_deinit,
    .reset = trace_capture_usb_reset,
    .open = trace_capture_usb_open,
    .control_xfer_cb = trace_capture_usb_control_xfer_cb,
    .xfer_cb = trace_capture_usb_xfer_cb,
    .sof = NULL,
};

#endif
