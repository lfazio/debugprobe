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

/*
 * Parallel trace port capture (see trace_capture.h for the USB protocol).
 *
 * Sampling: a PIO state machine waits for each TRACECLK edge, optionally waits a few more
 * cycles (the sample delay), then shifts in the TRACEDATA pins (1, 2 or 4). Clock and data go
 * through the same input synchronisers, so their skew does not depend on the PIO clock. A
 * word holds 32 / width samples, the first in the low bits (shift right).
 *
 * Raw mode: wait, in, wait, in, with autopush every 32 bits. Each clock phase must last longer
 * than the delay plus two PIO cycles.
 *
 * Squash mode: two state machines, so that nothing but sampling sits on the sampling path.
 * The sampler aligns once on the idle word, then samples like the raw mode (autopush):
 *    0  wait first_edge [d]     align: the last 32 bits (the ISR keeps shifting once full),
 *    1  in pins, w                     copied after the first sample of each clock period,
 *    2  mov x, isr                     are compared with the idle word rotated by one sample:
 *    3  mov isr, x                     a match means the period ends on a word boundary
 *    4  wait !first_edge [d]           (with 1 or 2 bits a byte spans several periods: they
 *    5  in pins, w                     are all checked, whichever the start fell on). Same
 *    6  jmp x!=y, 0                    bits, shift counter back to 0: no autopush yet
 *    7  mov isr, null           aligned: the next word starts here
 *    8  wait first_edge [d]     <- wrap target: one period, autopush every 32 bits
 *    9  in pins, w
 *   10  wait !first_edge [d]
 *   11  in pins, w              -> wrap
 * The idle pattern repeats every 16 or 32 bits, so the window one sample before a boundary is
 * the idle word rotated left by one sample. At most two instructions sit between two samples
 * of the alignment loop, which makes it the slowest part: a sample may come late, but must
 * stay before the next edge, so each clock phase must last more than (5 + 2 d) / 2 PIO cycles
 * while it runs (at 150 MHz and d = 1, TRACECLK up to about 21 MHz; the target's clk_sys up to
 * about 42 MHz, its TPIU clock being clk_sys / 2). The port is idle then (no trace yet). The
 * sampling loop itself only needs a clock phase longer than d + 2 cycles. A DMA channel moves
 * each word to the second state machine, which keeps the words that are not the idle word:
 *    0  pull block              <- wrap target
 *    1  mov x, osr
 *    2  jmp x!=y, 4
 *    3  jmp 0                   idle word: dropped
 *    4  mov isr, osr
 *    5  push block              trace data (and the syncs in it): kept -> wrap
 * The idle word carries no data: dropping all of them keeps the TPIU stream whole, and the
 * words stay on the 16-bit grid of the port. Y holds the idle word in the second state
 * machine, the rotated one in the sampler.
 * Overflow: the sampler stalled on its full FIFO (RXSTALL), or the second state machine's TX
 * FIFO was full when the DMA wrote to it (TXOVER).
 *
 * Measured with two RP2350-Zero boards (target: dual Cortex-M33, 2 and 1 bits): the target at
 * 24 and 30 MHz decodes to the same path as OpenCSD, with no error. At 36 MHz the target's
 * trace pins, toggling all the time in continuous mode, disturbed the SWD wires of the hand
 * wiring (halts and memory accesses failing), whatever the probe captured; the host drives
 * those pins only while a capture runs, at 2 mA with slow edges.
 *
 * Storage: a DMA channel moves the PIO FIFO into the ring and chains to a second channel that
 * writes the ring address back into the first one's WRITE_ADDR_TRIG, so the ring wraps with
 * no CPU involvement. Each wrap raises an interrupt that only counts it.
 */

#include "trace_capture.h"

#include <string.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pio_instructions.h"
#include "hardware/sync.h"

#include "probe_config.h"

#ifndef PROBE_TRACE_PIO
#define PROBE_TRACE_PIO pio2
#endif
#ifndef PROBE_TRACE_RING_BYTES
#define PROBE_TRACE_RING_BYTES (256 * 1024)
#endif
#define TRACE_MAX_WIDTH 4
#define RING_WORDS (PROBE_TRACE_RING_BYTES / 4)
#define TRACE_DMA_IRQ DMA_IRQ_1
#define READ_CHUNK 16384u           /* bytes per bulk transfer (TinyUSB lengths are 16 bits) */

static uint32_t ring[RING_WORDS] __attribute__((aligned(4)));
static uint32_t ring_addr;          /* read by the control DMA channel */

static PIO pio = PROBE_TRACE_PIO;
static int sm = -1;                 /* sampler */
static int sq_sm = -1;              /* squash mode: drops the idle words */
static int prog_offset = -1, sq_offset = -1;
static uint16_t prog_insns[16], sq_insns[8];
static struct pio_program prog = { .instructions = prog_insns, .length = 0, .origin = -1 };
static struct pio_program sq_prog = { .instructions = sq_insns, .length = 0, .origin = -1 };
static int data_ch = -1, ctrl_ch = -1;
static int relay_ch = -1;           /* squash mode: sampler FIFO -> second state machine */
#define ALIGN_LEN 8                 /* instructions of the alignment loop */

static volatile uint32_t wraps;
static enum trace_state state = TRACE_IDLE;
static struct trace_start params;
static bool overflow;
static bool aligned;                /* squash mode: the state machine left its alignment loop */
static uint64_t frozen_total;       /* bytes written, once frozen */

/* USB */
static uint8_t itf_num = 0xff;
static uint8_t ep_in;
static uint8_t ctrl_buf[32];
static uint32_t send_pos, send_left;    /* ring offset and bytes still to queue */

static void dma_wrap_irq(void)
{
    if (dma_irqn_get_channel_status(TRACE_DMA_IRQ - DMA_IRQ_0, data_ch)) {
        dma_irqn_acknowledge_channel(TRACE_DMA_IRQ - DMA_IRQ_0, data_ch);
        wraps++;
    }
}

void trace_capture_init(void)
{
    sm = pio_claim_unused_sm(pio, true);
    sq_sm = pio_claim_unused_sm(pio, true);
    data_ch = dma_claim_unused_channel(true);
    ctrl_ch = dma_claim_unused_channel(true);
    relay_ch = dma_claim_unused_channel(true);
    ring_addr = (uint32_t) ring;

    uint const pins[] = { PROBE_TRACE_CLK_PIN, PROBE_TRACE_DATA_PIN, PROBE_TRACE_DATA_PIN + 1,
                          PROBE_TRACE_DATA_PIN + 2, PROBE_TRACE_DATA_PIN + 3 };
    static_assert(TRACE_MAX_WIDTH == 4, "four data pins");
    for (uint i = 0; i < count_of(pins); i++) {
        pio_gpio_init(pio, pins[i]);        /* clears the pad isolation as well */
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_disable_pulls(pins[i]);        /* erratum RP2350-E9: no pull-downs */
        gpio_set_input_enabled(pins[i], true);
    }
    irq_add_shared_handler(TRACE_DMA_IRQ, dma_wrap_irq, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    irq_set_enabled(TRACE_DMA_IRQ, true);
}

static void capture_halt(void)
{
    pio_sm_set_enabled(pio, sm, false);
    pio_sm_set_enabled(pio, sq_sm, false);
    dma_channel_abort(relay_ch);
    dma_irqn_set_channel_enabled(TRACE_DMA_IRQ - DMA_IRQ_0, data_ch, false);
    /* unchain first: an aborted channel must not restart the control channel */
    hw_write_masked(&dma_hw->ch[data_ch].al1_ctrl, (uint) data_ch << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB,
                    DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS);
    dma_channel_abort(data_ch);
    dma_channel_abort(ctrl_ch);
    dma_irqn_acknowledge_channel(TRACE_DMA_IRQ - DMA_IRQ_0, data_ch);
    if (prog_offset >= 0) {
        pio_remove_program(pio, &prog, prog_offset);
        prog_offset = -1;
    }
    if (sq_offset >= 0) {
        pio_remove_program(pio, &sq_prog, sq_offset);
        sq_offset = -1;
    }
}

/* Y = `word`, through the TX FIFO (the sampler's is unused: its RX FIFO is joined) */
static void load_y(uint s, bool joined, uint32_t word)
{
    if (joined)
        hw_clear_bits(&pio->sm[s].shiftctrl, PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS);
    pio_sm_put(pio, s, word);
    pio_sm_exec(pio, s, pio_encode_pull(false, true));
    pio_sm_exec(pio, s, pio_encode_mov(pio_y, pio_osr));
    if (joined)
        hw_set_bits(&pio->sm[s].shiftctrl, PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS);
}

static uint32_t overflow_bits(void)
{
    return (1u << (PIO_FDEBUG_RXSTALL_LSB + sm)) | (1u << (PIO_FDEBUG_TXOVER_LSB + sq_sm));
}

/* wait, in, wait, in: one TRACECLK period */
static uint emit_period(uint n, bool first_edge, uint d, uint width)
{
    prog_insns[n++] = pio_encode_wait_gpio(first_edge, PROBE_TRACE_CLK_PIN) | pio_encode_delay(d);
    prog_insns[n++] = pio_encode_in(pio_pins, width);
    prog_insns[n++] = pio_encode_wait_gpio(!first_edge, PROBE_TRACE_CLK_PIN) | pio_encode_delay(d);
    prog_insns[n++] = pio_encode_in(pio_pins, width);
    return n;
}

static void capture_start(struct trace_start const *p)
{
    capture_halt();
    params = *p;
    params.delay &= 0x1f;
    params.first_edge = !!params.first_edge;
    if (params.width != 1 && params.width != 2)
        params.width = TRACE_MAX_WIDTH;
    bool squash = params.mode == TRACE_MODE_SQUASH;
    uint d = params.delay, w = params.width, wrap_target = 0;
    uint n = 0;
    if (squash) {
        prog_insns[n++] = pio_encode_wait_gpio(params.first_edge, PROBE_TRACE_CLK_PIN) | pio_encode_delay(d);
        prog_insns[n++] = pio_encode_in(pio_pins, w);
        prog_insns[n++] = pio_encode_mov(pio_x, pio_isr);
        prog_insns[n++] = pio_encode_mov(pio_isr, pio_x);
        prog_insns[n++] = pio_encode_wait_gpio(!params.first_edge, PROBE_TRACE_CLK_PIN) | pio_encode_delay(d);
        prog_insns[n++] = pio_encode_in(pio_pins, w);
        prog_insns[n++] = pio_encode_jmp_x_ne_y(0);
        prog_insns[n++] = pio_encode_mov(pio_isr, pio_null);
        wrap_target = n;
        static_assert(ALIGN_LEN == 8, "alignment loop");
    }
    n = emit_period(n, params.first_edge, d, w);
    prog.length = n;
    prog_offset = pio_add_program(pio, &prog);     /* jump targets relocated by the SDK */

    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, prog_offset + wrap_target, prog_offset + n - 1);
    sm_config_set_in_pins(&c, PROBE_TRACE_DATA_PIN);
#if PICO_PIO_VERSION > 0
    sm_config_set_in_pin_count(&c, w);
#endif
    sm_config_set_in_shift(&c, true, true, 32);     /* right: first sample in bits 3:0 */
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(pio, sm, prog_offset, &c);
    pio_sm_set_consecutive_pindirs(pio, sm, PROBE_TRACE_DATA_PIN, TRACE_MAX_WIDTH, false);
    if (squash)     /* the window one sample before a word boundary */
        load_y(sm, true, params.idle_word << w | params.idle_word >> (32 - w));
    pio_sm_exec(pio, sm, pio_encode_mov(pio_isr, pio_null));
    pio_sm_exec(pio, sm, pio_encode_jmp(prog_offset));

    uint src_sm = sm;
    if (squash) {
        n = 0;
        sq_insns[n++] = pio_encode_pull(false, true);
        sq_insns[n++] = pio_encode_mov(pio_x, pio_osr);
        sq_insns[n++] = pio_encode_jmp_x_ne_y(4);
        sq_insns[n++] = pio_encode_jmp(0);
        sq_insns[n++] = pio_encode_mov(pio_isr, pio_osr);
        sq_insns[n++] = pio_encode_push(false, true);
        sq_prog.length = n;
        sq_offset = pio_add_program(pio, &sq_prog);
        pio_sm_config q = pio_get_default_sm_config();
        sm_config_set_wrap(&q, sq_offset, sq_offset + n - 1);
        sm_config_set_clkdiv_int_frac(&q, 1, 0);
        pio_sm_init(pio, sq_sm, sq_offset, &q);
        load_y(sq_sm, false, params.idle_word);
        pio_sm_exec(pio, sq_sm, pio_encode_jmp(sq_offset));

        dma_channel_config rc = dma_channel_get_default_config(relay_ch);
        channel_config_set_transfer_data_size(&rc, DMA_SIZE_32);
        channel_config_set_read_increment(&rc, false);
        channel_config_set_write_increment(&rc, false);
        channel_config_set_dreq(&rc, pio_get_dreq(pio, sm, false));
        channel_config_set_high_priority(&rc, true);
        dma_channel_configure(relay_ch, &rc, &pio->txf[sq_sm], &pio->rxf[sm],
                              dma_encode_endless_transfer_count(), true);
        src_sm = sq_sm;
    }

    dma_channel_config dc = dma_channel_get_default_config(data_ch);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, false);
    channel_config_set_write_increment(&dc, true);
    channel_config_set_dreq(&dc, pio_get_dreq(pio, src_sm, false));
    channel_config_set_chain_to(&dc, ctrl_ch);
    channel_config_set_high_priority(&dc, true);
    dma_channel_configure(data_ch, &dc, ring, &pio->rxf[src_sm], RING_WORDS, false);

    dma_channel_config cc = dma_channel_get_default_config(ctrl_ch);
    channel_config_set_transfer_data_size(&cc, DMA_SIZE_32);
    channel_config_set_read_increment(&cc, false);
    channel_config_set_write_increment(&cc, false);
    channel_config_set_high_priority(&cc, true);
    dma_channel_configure(ctrl_ch, &cc, &dma_hw->ch[data_ch].al2_write_addr_trig, &ring_addr, 1, false);

    wraps = 0;
    overflow = false;
    frozen_total = 0;
    dma_irqn_acknowledge_channel(TRACE_DMA_IRQ - DMA_IRQ_0, data_ch);
    dma_irqn_set_channel_enabled(TRACE_DMA_IRQ - DMA_IRQ_0, data_ch, true);
    dma_channel_start(data_ch);
    pio->fdebug = overflow_bits();
    if (squash)
        pio_sm_set_enabled(pio, sq_sm, true);
    pio_sm_set_enabled(pio, sm, true);
    state = TRACE_RUNNING;
}

/* Bytes written since the start. Interrupts off: a finished ring is either counted in `wraps`
 * or still pending, never both. Its channel may not be back at the start of the ring yet (the
 * control channel has not run): its address is then the end of the ring, the same as 0. */
static uint64_t written(void)
{
    uint32_t save = save_and_disable_interrupts();
    uint32_t off = dma_hw->ch[data_ch].write_addr - ring_addr;
    uint32_t n = wraps + (dma_irqn_get_channel_status(TRACE_DMA_IRQ - DMA_IRQ_0, data_ch) ? 1 : 0);
    restore_interrupts(save);
    if (off >= PROBE_TRACE_RING_BYTES)
        off = 0;
    return (uint64_t) n * PROBE_TRACE_RING_BYTES + off;
}

static bool sm_aligned(void)
{
    return prog_offset >= 0 && pio_sm_get_pc(pio, sm) >= (uint) prog_offset + ALIGN_LEN;
}

/* Wait (bounded) for a condition on the state machines or FIFOs. */
static bool settle(bool (*done)(void))
{
    for (int i = 0; i < 10000; i++)
        if (done())
            return true;
    return done();
}

static bool sampler_drained(void)
{
    return pio_sm_is_rx_fifo_empty(pio, sm);
}

/* the second state machine waits on its PULL, everything it kept is in the ring */
static bool squash_drained(void)
{
    uint pc = pio_sm_get_pc(pio, sq_sm);
    return pio_sm_is_tx_fifo_empty(pio, sq_sm) && pc == (uint) sq_offset &&
           pio_sm_is_rx_fifo_empty(pio, sq_sm);
}

static void capture_stop(void)
{
    if (state != TRACE_RUNNING)
        return;
    pio_sm_set_enabled(pio, sm, false);
    aligned = sm_aligned();
    /* the DMA empties what the sampler had already pushed, through the second state machine
     * in squash mode; the word the sampler was filling is lost (the port is idle by then) */
    settle(sampler_drained);
    if (params.mode == TRACE_MODE_SQUASH)
        settle(squash_drained);
    overflow = pio->fdebug & overflow_bits();
    frozen_total = written();
    capture_halt();
    state = TRACE_FROZEN;
}

static bool clk_toggling(void)
{
    bool first = gpio_get(PROBE_TRACE_CLK_PIN);
    for (int i = 0; i < 2000; i++)
        if (gpio_get(PROBE_TRACE_CLK_PIN) != first)
            return true;
    return false;
}

static void fill_status(struct trace_status *st)
{
    memset(st, 0, sizeof(*st));
    uint64_t total = state == TRACE_RUNNING ? written() : frozen_total;
    if (state == TRACE_RUNNING)
        aligned = sm_aligned();
    st->state = state;
    st->overflow = state == TRACE_RUNNING
        ? !!(pio->fdebug & overflow_bits()) : overflow;
    st->clk_toggling = clk_toggling();
    st->delay = params.delay;
    st->mode = params.mode;
    st->first_edge = params.first_edge;
    st->width = params.width;
    /* squash: out of the alignment loop once the idle word was seen */
    st->aligned = params.mode == TRACE_MODE_SQUASH && aligned;
    st->pins = gpio_get_all();
    st->total_bytes = total;
    st->ring_bytes = PROBE_TRACE_RING_BYTES;
    if (total > PROBE_TRACE_RING_BYTES) {
        st->valid = PROBE_TRACE_RING_BYTES;
        st->oldest = total % PROBE_TRACE_RING_BYTES;
    } else {
        st->valid = total;
        st->oldest = 0;
    }
}

static void fill_info(struct trace_info *in)
{
    memset(in, 0, sizeof(*in));
    in->magic = TRACE_MAGIC;
    in->version = TRACE_PROTOCOL_VERSION;
    in->clk_pin = PROBE_TRACE_CLK_PIN;
    in->data_pin = PROBE_TRACE_DATA_PIN;
    in->width = TRACE_MAX_WIDTH;
    in->ring_bytes = PROBE_TRACE_RING_BYTES;
    in->sys_clk_hz = clock_get_hz(clk_sys);
}

/* Queue the next piece of a read on the bulk IN endpoint (USB task). */
static void send_next(uint8_t rhport)
{
    if (!send_left || usbd_edpt_busy(rhport, ep_in))
        return;
    uint32_t n = send_left;
    if (n > READ_CHUNK)
        n = READ_CHUNK;
    if (send_pos + n > PROBE_TRACE_RING_BYTES)
        n = PROBE_TRACE_RING_BYTES - send_pos;      /* up to the end of the ring, then wrap */
    if (usbd_edpt_xfer(rhport, ep_in, (uint8_t *) ring + send_pos, (uint16_t) n)) {
        send_pos = (send_pos + n) % PROBE_TRACE_RING_BYTES;
        send_left -= n;
    }
}

static void start_read(uint8_t rhport, uint32_t offset, uint32_t length)
{
    struct trace_status st;
    fill_status(&st);
    send_left = 0;
    if (state != TRACE_FROZEN || offset >= st.valid)
        return;
    if (length > st.valid - offset)
        length = st.valid - offset;
    send_pos = (st.oldest + offset) % PROBE_TRACE_RING_BYTES;
    send_left = length;
    send_next(rhport);
}

/* --------------------------------------------------------------- USB class driver */

void trace_capture_usb_init(void)
{
}

bool trace_capture_usb_deinit(void)
{
    return true;
}

void trace_capture_usb_reset(uint8_t rhport)
{
    (void) rhport;
    itf_num = 0xff;
    send_left = 0;
}

uint16_t trace_capture_usb_open(uint8_t rhport, tusb_desc_interface_t const *itf_desc, uint16_t max_len)
{
    TU_VERIFY(itf_desc->bInterfaceClass == TUSB_CLASS_VENDOR_SPECIFIC &&
              itf_desc->bInterfaceSubClass == TRACE_INTERFACE_SUBCLASS &&
              itf_desc->bInterfaceProtocol == TRACE_INTERFACE_PROTOCOL, 0);
    uint16_t const len = sizeof(tusb_desc_interface_t) + sizeof(tusb_desc_endpoint_t);
    TU_VERIFY(max_len >= len, 0);
    tusb_desc_endpoint_t const *ep = (tusb_desc_endpoint_t const *) (itf_desc + 1);
    TU_VERIFY(usbd_edpt_open(rhport, ep), 0);
    ep_in = ep->bEndpointAddress;
    itf_num = itf_desc->bInterfaceNumber;
    return len;
}

bool trace_capture_usb_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    if (request->bmRequestType_bit.type != TUSB_REQ_TYPE_CLASS ||
        request->bmRequestType_bit.recipient != TUSB_REQ_RCPT_INTERFACE ||
        (request->wIndex & 0xff) != itf_num)
        return false;

    if (stage == CONTROL_STAGE_DATA && request->bRequest == TRACE_REQ_START) {
        struct trace_start p;
        memcpy(&p, ctrl_buf, sizeof(p));
        send_left = 0;
        aligned = false;
        capture_start(&p);
        return true;
    }
    if (stage == CONTROL_STAGE_DATA && request->bRequest == TRACE_REQ_READ) {
        uint32_t offset, length;
        memcpy(&offset, ctrl_buf, 4);
        memcpy(&length, ctrl_buf + 4, 4);
        start_read(rhport, offset, length);
        return true;
    }
    if (stage != CONTROL_STAGE_SETUP)
        return true;

    switch (request->bRequest) {
    case TRACE_REQ_INFO:
        fill_info((struct trace_info *) ctrl_buf);
        return tud_control_xfer(rhport, request, ctrl_buf,
                                TU_MIN(request->wLength, sizeof(struct trace_info)));
    case TRACE_REQ_STATUS:
        fill_status((struct trace_status *) ctrl_buf);
        return tud_control_xfer(rhport, request, ctrl_buf,
                                TU_MIN(request->wLength, sizeof(struct trace_status)));
    case TRACE_REQ_START:
        if (request->wLength != sizeof(struct trace_start))
            return false;
        return tud_control_xfer(rhport, request, ctrl_buf, sizeof(struct trace_start));
    case TRACE_REQ_STOP:
        capture_stop();
        return tud_control_status(rhport, request);
    case TRACE_REQ_READ:
        if (request->wLength != 8)
            return false;
        return tud_control_xfer(rhport, request, ctrl_buf, 8);
    default:
        return false;
    }
}

bool trace_capture_usb_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{
    (void) xferred_bytes;
    if (ep_addr != ep_in)
        return false;
    if (result != XFER_RESULT_SUCCESS)
        send_left = 0;
    send_next(rhport);
    return true;
}
