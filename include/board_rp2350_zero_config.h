/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2023 Raspberry Pi (Trading) Ltd.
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

#ifndef BOARD_RP2350_ZERO_CONFIG_H_
#define BOARD_RP2350_ZERO_CONFIG_H_

/*
 * RP2350-Zero (Waveshare layout, also sold as "RP2350 Zero Pico 2"): same SWD and UART
 * pins as the Pico configuration, all on the edge castellations. The on-board LED is a
 * WS2812 on GPIO16, not a plain GPIO LED, so no status LED is configured yet.
 *
 * Reserved for the parallel trace capture (TRACECLK, then TRACEDATA[3:0] on consecutive
 * pins for the PIO "in" instruction): GPIO7, GPIO8-11.
 */

#define PROBE_IO_RAW
#define PROBE_CDC_UART

// PIO config
#define PROBE_SM 0
#define PROBE_PIN_OFFSET 2
#if defined(PROBE_SWD_SWAPPED)  // SWCLK and SWDIO crossed in the wiring
#define PROBE_PIN_SWCLK (PROBE_PIN_OFFSET + 1) // 3
#define PROBE_PIN_SWDIO (PROBE_PIN_OFFSET + 0) // 2
#else
#define PROBE_PIN_SWCLK (PROBE_PIN_OFFSET + 0) // 2
#define PROBE_PIN_SWDIO (PROBE_PIN_OFFSET + 1) // 3
#endif
// Target reset config
#define PROBE_PIN_RESET 1

// UART config
#define PROBE_UART_TX 4
#define PROBE_UART_RX 5
#define PROBE_UART_INTERFACE uart1
#define PROBE_UART_BAUDRATE 115200

#define PROBE_PRODUCT_STRING "Debugprobe on Zero (CMSIS-DAP)" // at most 31 characters

// Parallel trace capture (src/trace_capture.c): TRACECLK, then TRACEDATA[3:0] on the next pins
// (both can be overridden at build time, for another wiring)
#define PROBE_TRACE_CAPTURE
#ifndef PROBE_TRACE_CLK_PIN
#define PROBE_TRACE_CLK_PIN 7
#endif
#ifndef PROBE_TRACE_DATA_PIN
#define PROBE_TRACE_DATA_PIN 8
#endif

#endif
