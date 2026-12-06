// usbcomcross - two COM ports on one board, connected by a real UART.
//
// The RP2040-Zero board enumerates on USB with three CDC interfaces:
//
//   port A    - bridge to UART0 (GP0 TX / GP1 RX);
//   port B    - bridge to UART1 (GP4 TX / GP5 RX);
//   control   - control, statistics and fault injection.
//
// Ports A and B are connected on the board itself by two jumpers:
//
//   GP0 -> GP5      TX of port A to RX of port B
//   GP4 -> GP1      TX of port B to RX of port A
//
// and two more if hardware flow control is needed (the flow command):
//
//   GP3 -> GP6      RTS of port A to CTS of port B
//   GP7 -> GP2      RTS of port B to CTS of port A
//
// A byte written to port A goes out on a real line at the speed the host set
// with SET_LINE_CODING and is received by a real receiver - so inter-byte
// gaps, framing errors on mismatched settings and BREAK are all visible. This
// is what sets the board apart from com0com, which crosses the data inside the
// driver, where no baud rate exists at all.
//
// No logs go to a UART: both UARTs are taken by the bridge. Everything the
// firmware has to say goes to the control port.

#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "pico/unique_id.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "hardware/structs/ioqspi.h"
#include "hardware/structs/sio.h"

#include "tusb.h"

#include "ws2812.pio.h"

#define FW_VERSION      "0.4"

#define PIN_WS2812      PICO_DEFAULT_WS2812_PIN     // 16 on the RP2040-Zero

#define PIN_A_TX        0       // UART0 TX  -> jumper to GP5
#define PIN_A_RX        1       // UART0 RX  <- jumper from GP4
#define PIN_A_CTS       2       // UART0 CTS <- jumper from GP7
#define PIN_A_RTS       3       // UART0 RTS -> jumper to GP6
#define PIN_B_TX        4       // UART1 TX  -> jumper to GP1
#define PIN_B_RX        5       // UART1 RX  <- jumper from GP0
#define PIN_B_CTS       6       // UART1 CTS <- jumper from GP3
#define PIN_B_RTS       7       // UART1 RTS -> jumper to GP2

#define ITF_A           0
#define ITF_B           1
#define ITF_CTL         2

#define BTN_POLL_MS     20
#define BTN_BOOTSEL_MS  3000    // holding BOOT: enter BOOTSEL without replugging the cable

#ifndef MIN
#define MIN(a, b)       ((a) < (b) ? (a) : (b))
#endif

//--------------------------------------------------------------------
// Ring buffer
//--------------------------------------------------------------------
// Single writer, single reader, lock-free: the indices grow monotonically and
// are masked only when accessing memory. On Cortex-M0+ reads and writes of an
// aligned uint32_t are atomic, so an interrupt handler and the main loop can
// work on opposite ends of the buffer without disabling interrupts.

#define RING_BITS       12
#define RING_SIZE       (1u << RING_BITS)
#define RING_MASK       (RING_SIZE - 1u)

typedef struct {
    uint8_t          buf[RING_SIZE];
    volatile uint32_t head;     // moved by the writer
    volatile uint32_t tail;     // moved by the reader
} ring_t;

static inline uint32_t ring_count(ring_t const *r) { return r->head - r->tail; }
static inline uint32_t ring_space(ring_t const *r) { return RING_SIZE - (r->head - r->tail); }

static inline bool ring_put(ring_t *r, uint8_t b)
{
    if (r->head - r->tail >= RING_SIZE) return false;
    r->buf[r->head & RING_MASK] = b;
    __dmb();                    // the byte must land before the reader sees the new head
    r->head++;
    return true;
}

static inline bool ring_get(ring_t *r, uint8_t *b)
{
    if (r->head == r->tail) return false;
    *b = r->buf[r->tail & RING_MASK];
    __dmb();
    r->tail++;
    return true;
}

static inline void ring_clear(ring_t *r) { r->tail = r->head; }

//--------------------------------------------------------------------
// Port
//--------------------------------------------------------------------

// The injected delay stores one timestamp per batch rather than per byte - per
// whatever came from USB in one read. Tests need a pause before a reply, not
// individual bytes smeared apart, and a mark per byte would cost 16 KB per port.
#define MARKS_SIZE      256u
#define MARKS_MASK      (MARKS_SIZE - 1u)

typedef struct {
    uint32_t        start;      // to_uart.head when the batch entered the ring
    absolute_time_t ready_at;   // do not release it to the line before this
} mark_t;

#define INJECT_MS_MAX   60000u

// A byte captured by tap, with its receive time and line error flags.
#define TAP_SIZE        1024u
#define TAP_MASK        (TAP_SIZE - 1u)

#define TAP_FE          0x1     // same bits as in UARTDR above the byte, shifted by 8
#define TAP_PE          0x2
#define TAP_BE          0x4
#define TAP_OE          0x8

typedef struct {
    uint64_t        t_us;       // end of the stop bit, us since board start
    uint8_t         byte;
    uint8_t         flags;
} tap_rec_t;

// Fault rule. Works not by probability but by frames - bytes from USB with no
// gap longer than gap_ms between them, usually one write by the application.
// A rule waits for a frame (any, or one starting with a pattern), skips `skip`
// matching frames and applies the action to the next `times` frames.
#define RULES_MAX           8
#define RULE_PATTERN_MAX    16
#define GAP_MS_DEFAULT      5
#define GAP_MS_MAX          1000u

typedef enum {
    RULE_DELAY,     // arg - ms, the whole frame
    RULE_DROP,      // arg - from which byte, arg2 - how many, 0 - to the end
    RULE_CORRUPT,   // arg - which byte, arg2 - what to xor it with
    RULE_CUT,       // arg - how many bytes to keep
} rule_action_t;

typedef struct {
    uint16_t        id;         // 0 - slot is free
    rule_action_t   action;
    uint32_t        arg, arg2;
    uint8_t         pattern[RULE_PATTERN_MAX];
    uint8_t         care[RULE_PATTERN_MAX];     // 0 - any byte at this position
    uint8_t         pattern_len;                // 0 - any frame matches
    uint32_t        skip;       // how many matching frames to skip
    uint32_t        times;      // how many times to apply, 0 - no limit
    uint32_t        seen;       // matching frames seen
    uint32_t        hits;       // of them, applied to
} rule_t;

typedef struct {
    char const     *name;
    uart_inst_t    *uart;
    uint            pin_tx, pin_rx, pin_cts, pin_rts;
    uint8_t         itf;

    ring_t          to_uart;    // from USB to the line
    ring_t          to_usb;     // from the line to USB

    cdc_line_coding_t coding;
    uint32_t        actual_baud;
    bool            dtr, rts;

    bool            open_pending;   // port was just opened: start from a clean slate

    bool            flow;       // RTS/CTS enabled by the flow command
    volatile bool   rx_held;    // receive held back: ring to USB is full, RTS deasserted

    bool            brk_active; // holding BREAK on the line
    bool            brk_forever;
    absolute_time_t brk_until;

    uint32_t        drop_ppm;   // injection: probability of losing a byte on the way to the line
    uint32_t        corrupt_ppm;// injection: probability of flipping one bit in it
    uint32_t        delay_ms;   // injection: hold a batch before the line exactly this long
    uint32_t        jitter_ms;  // injection: plus a random amount from zero up to this

    // Queue of delayed batch marks. Written and read only by the main loop.
    mark_t          marks[MARKS_SIZE];
    uint32_t        marks_head, marks_tail;
    absolute_time_t last_ready;

    uint32_t        bit_us, char_us;    // bit and character time at the current format

    // Injection generators, separate per port, so that a seed gives the same
    // result regardless of traffic on the other one: rng_bytes decides per byte
    // (drop, corrupt), rng_batch per batch (jitter).
    uint32_t        rng_bytes, rng_batch;

    // Frames and rules. All of it - main loop only.
    uint32_t        gap_ms;
    absolute_time_t usb_seen;       // when CDC last had data
    bool            in_frame;
    bool            frame_decided;  // what to do with the frame is already decided
    bool            frame_marked;   // the rule's delay mark is already placed
    rule_t         *frame_rule;     // rule of the current frame, NULL - none
    absolute_time_t frame_start;
    uint32_t        frame_pos;      // frame bytes passed through the rule
    uint8_t         stage[RULE_PATTERN_MAX];    // held-back start of the frame
    uint8_t         stage_len;
    rule_t          rules[RULES_MAX];

    // Tap into the control port of what this port receives from the line.
    // Written by the interrupt handler, read by the main loop.
    bool            tap;
    tap_rec_t       tap_buf[TAP_SIZE];
    volatile uint32_t tap_head, tap_tail;
    volatile uint32_t tap_skipped;      // did not fit into tap_buf
    uint32_t        tap_skipped_shown;

    // Counters. Written from the main loop, except from_line and err_*, which
    // come from the interrupt handler; 32-bit, read atomically.
    uint32_t        from_usb, to_line, from_line, to_usb_cnt;
    volatile uint32_t err_framing, err_parity, err_break, err_overrun;
    volatile uint32_t ovf_to_usb, flow_holds;
    uint32_t        ovf_to_uart, injected_drop, injected_corrupt, frames;
} port_t;

// No initializers: the rings and marks take up almost all of port_t, and with
// them the whole array would land in .data - tens of kilobytes of zeros in
// flash, copied to RAM at startup as well. port_init() sets the constant parts.
static port_t ports[2];

#define PORT_A  (&ports[0])
#define PORT_B  (&ports[1])

static inline port_t *port_peer(port_t const *p) { return p == PORT_A ? PORT_B : PORT_A; }

static bool led_enabled = true;
static absolute_time_t led_activity_until;
static absolute_time_t led_error_until;
static uint32_t        err_total_seen;

static void led_set(uint8_t r, uint8_t g, uint8_t b);

//--------------------------------------------------------------------
// Generator for fault injection
//--------------------------------------------------------------------

// xorshift32: fast and reproducible; cryptographic strength is not needed here.
static inline uint32_t rng_next(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *state = x;
}

static inline bool rng_hit(uint32_t *state, uint32_t ppm)
{
    return ppm && (rng_next(state) % 1000000u) < ppm;
}

static uint32_t rng_seed;

// Initial states from the seed: mix it so that neighbouring seeds do not give
// similar sequences, and avoid zero, which xorshift never leaves.
static uint32_t rng_mix(uint32_t x)
{
    x += 0x9E3779B9u;
    x ^= x >> 16;
    x *= 0x85EBCA6Bu;
    x ^= x >> 13;
    x *= 0xC2B2AE35u;
    x ^= x >> 16;
    return x ? x : 1u;
}

static void ports_seed(uint32_t seed)
{
    rng_seed = seed;
    for (uint32_t i = 0; i < 2; i++) {
        ports[i].rng_bytes = rng_mix(seed ^ rng_mix(2 * i + 1));
        ports[i].rng_batch = rng_mix(seed ^ rng_mix(2 * i + 2));
    }
}

//--------------------------------------------------------------------
// UART
//--------------------------------------------------------------------

// The frame format is written to UARTLCR_H bypassing uart_set_format(): the SDK
// API has no mark and space. The PL011 supports them with the SPS bit (stick
// parity): together with PEN it makes the parity bit constant - one when EPS = 0
// and zero when EPS = 1. The write order is the same as in the SDK: disable the
// UART, wait for the character in flight to finish - 15 bits, with margin -
// and only then touch the register.
static void port_write_lcr(port_t *p, uint32_t lcr)
{
    uart_hw_t *hw = uart_get_hw(p->uart);
    uint32_t const cr = hw->cr;

    if (cr & UART_UARTCR_UARTEN_BITS) {
        hw_clear_bits(&hw->cr, UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS | UART_UARTCR_RXE_BITS);
        busy_wait_us(15u * 1000000u / p->actual_baud);
    }

    hw_write_masked(&hw->lcr_h, lcr,
                    UART_UARTLCR_H_WLEN_BITS | UART_UARTLCR_H_STP2_BITS | UART_UARTLCR_H_PEN_BITS |
                    UART_UARTLCR_H_EPS_BITS | UART_UARTLCR_H_SPS_BITS);
    hw->cr = cr;
}

static void port_apply_coding(port_t *p)
{
    uint data_bits = p->coding.data_bits;
    if (data_bits < 5 || data_bits > 8) data_bits = 8;      // PL011 cannot do 16 bits

    uint stop_bits = (p->coding.stop_bits == 0) ? 1 : 2;    // 1.5 stop bits rounded up to 2

    uint32_t lcr = ((data_bits - 5u) << UART_UARTLCR_H_WLEN_LSB) |
                   (stop_bits == 2 ? UART_UARTLCR_H_STP2_BITS : 0);

    // Parity in CDC: 0 none, 1 odd, 2 even, 3 mark, 4 space.
    switch (p->coding.parity) {
        case 1:  lcr |= UART_UARTLCR_H_PEN_BITS; break;
        case 2:  lcr |= UART_UARTLCR_H_PEN_BITS | UART_UARTLCR_H_EPS_BITS; break;
        case 3:  lcr |= UART_UARTLCR_H_PEN_BITS | UART_UARTLCR_H_SPS_BITS; break;
        case 4:  lcr |= UART_UARTLCR_H_PEN_BITS | UART_UARTLCR_H_EPS_BITS | UART_UARTLCR_H_SPS_BITS; break;
        default: break;
    }
    bool const parity = lcr & UART_UARTLCR_H_PEN_BITS;

    uint32_t baud = p->coding.bit_rate ? p->coding.bit_rate : 115200u;

    p->actual_baud = uart_set_baudrate(p->uart, baud);
    port_write_lcr(p, lcr);

    uint const frame_bits = 1u + data_bits + parity + stop_bits;
    p->bit_us  = 1000000u / p->actual_baud;
    p->char_us = frame_bits * 1000000u / p->actual_baud;
}

// Receive interrupts: on FIFO level and on timeout, when bytes stop coming.
// Written directly to the register: uart_set_irqs_enabled() also resets the
// FIFO threshold, and with flow enabled it is set to something else (port_set_flow).
#define RX_IRQS         (UART_UARTIMSC_RXIM_BITS | UART_UARTIMSC_RTIM_BITS)

#define RX_BATCH_MAX    64u     // take no more than this per interrupt

static void __not_in_flash_func(port_rx_isr)(port_t *p)
{
    uart_hw_t *hw = uart_get_hw(p->uart);

    // For tap. The PL011 does not say exactly when each byte arrived: the
    // interrupt comes on FIFO level - then the last byte was just received - or
    // on timeout, 32 bits of silence after it. The other bytes of the batch came
    // back to back before the last one: had there been a 32-bit gap between them,
    // the timeout would have taken them earlier. Hence the time of each one,
    // accurate to a fraction of a character.
    bool const tap = p->tap;
    uint64_t t_last = 0;
    if (tap) {
        t_last = time_us_64();
        if (hw->mis & UART_UARTMIS_RTMIS_BITS) t_last -= 32u * p->bit_us;
    }
    uint32_t const tap_start = p->tap_head;
    uint32_t tap_n = 0, n = 0;

    while (n < RX_BATCH_MAX && !(hw->fr & UART_UARTFR_RXFE_BITS)) {
        // With flow enabled a full ring does not overflow but holds back receive:
        // the bytes stay in the FIFO, the PL011 deasserts RTS as it fills, and the
        // far end stops by itself. The main loop releases it (port_rx_release)
        // once the host drains the ring.
        if (p->flow && !ring_space(&p->to_usb)) {
            hw->imsc = 0;
            p->rx_held = true;
            p->flow_holds++;
            break;
        }

        uint32_t const dr = hw->dr;     // the byte together with error flags in the upper bits

        // An entry in tap_buf is invisible to the reader until tap_head moves, so
        // t_us holds the byte's index in the batch for now - the time is filled in
        // once the batch size is known.
        if (tap) {
            if (p->tap_head + tap_n - p->tap_tail < TAP_SIZE) {
                tap_rec_t *r = &p->tap_buf[(tap_start + tap_n) & TAP_MASK];
                r->t_us  = n;
                r->byte  = (uint8_t)dr;
                r->flags = (uint8_t)((dr >> 8) & 0xF);
                tap_n++;
            } else {
                p->tap_skipped++;
            }
        }
        n++;

        if (dr & (UART_UARTDR_OE_BITS | UART_UARTDR_BE_BITS |
                  UART_UARTDR_PE_BITS | UART_UARTDR_FE_BITS)) {
            if (dr & UART_UARTDR_OE_BITS) p->err_overrun++;
            if (dr & UART_UARTDR_BE_BITS) p->err_break++;
            else if (dr & UART_UARTDR_PE_BITS) p->err_parity++;
            else if (dr & UART_UARTDR_FE_BITS) p->err_framing++;
            hw->rsr = 0;                // otherwise the flag sticks until the next write
        }

        // The byte goes into the stream even on error: a real port's driver does
        // the same, and the software under test sees exactly what it would see
        // on a live line.
        if (ring_put(&p->to_usb, (uint8_t)dr)) p->from_line++;
        else                                   p->ovf_to_usb++;
    }

    for (uint32_t i = 0; i < tap_n; i++) {
        tap_rec_t *r = &p->tap_buf[(tap_start + i) & TAP_MASK];
        r->t_us = t_last - (uint64_t)(n - 1u - (uint32_t)r->t_us) * p->char_us;
    }
    __dmb();
    p->tap_head = tap_start + tap_n;
}

static void __not_in_flash_func(uart0_isr)(void) { port_rx_isr(PORT_A); }
static void __not_in_flash_func(uart1_isr)(void) { port_rx_isr(PORT_B); }

// Release held-back receive. Flag first, then interrupts: otherwise an
// interrupt arriving in between would hold receive back again, and the flag
// cleared right after would leave the port deaf forever.
static void port_rx_release(port_t *p)
{
    p->rx_held = false;
    uart_get_hw(p->uart)->imsc = RX_IRQS;
}

// Released not as soon as one byte frees up but with a margin of a quarter ring:
// otherwise RTS would toggle on every byte.
static void port_rx_flow_task(port_t *p)
{
    if (p->rx_held && ring_space(&p->to_usb) >= RING_SIZE / 4) port_rx_release(p);
}

// Hardware flow control. The RTS and CTS pins are given to the UART only while
// flow is enabled; otherwise they are inputs pulled down - CTS is active low,
// so a port with flow disabled on the other side of the jumper does not stop
// the far end from transmitting.
static void port_set_flow(port_t *p, bool on)
{
    uart_hw_t *hw = uart_get_hw(p->uart);

    if (on) {
        // The receive interrupt threshold is also the RTS threshold: the PL011
        // deasserts RTS when the FIFO fills to this level. At the minimum of 4 bytes
        // RTS would drop between every interrupt arrival and its handling, and at
        // a megabaud the far end would stumble every few bytes. Half the FIFO
        // leaves 16 bytes of margin, and the timeout picks up the batch tail anyway.
        hw_write_masked(&hw->ifls, 2u << UART_UARTIFLS_RXIFLSEL_LSB, UART_UARTIFLS_RXIFLSEL_BITS);
        uart_set_hw_flow(p->uart, true, true);
        gpio_set_function(p->pin_rts, GPIO_FUNC_UART);
        gpio_set_function(p->pin_cts, GPIO_FUNC_UART);
    } else {
        uart_set_hw_flow(p->uart, false, false);
        gpio_set_function(p->pin_rts, GPIO_FUNC_NULL);
        gpio_set_function(p->pin_cts, GPIO_FUNC_NULL);
        hw_write_masked(&hw->ifls, 0u << UART_UARTIFLS_RXIFLSEL_LSB, UART_UARTIFLS_RXIFLSEL_BITS);
    }

    p->flow = on;
    if (!on && p->rx_held) port_rx_release(p);
}

static void port_init(port_t *p, char const *name, uart_inst_t *uart, uint8_t itf,
                      uint pin_tx, uint pin_rx, uint pin_cts, uint pin_rts)
{
    p->name    = name;
    p->uart    = uart;
    p->itf     = itf;
    p->pin_tx  = pin_tx;
    p->pin_rx  = pin_rx;
    p->pin_cts = pin_cts;
    p->pin_rts = pin_rts;
    p->gap_ms  = GAP_MS_DEFAULT;

    p->coding.bit_rate  = 115200;
    p->coding.data_bits = 8;
    p->coding.stop_bits = 0;
    p->coding.parity    = 0;

    uart_init(p->uart, 115200);
    gpio_set_function(p->pin_tx, GPIO_FUNC_UART);
    gpio_set_function(p->pin_rx, GPIO_FUNC_UART);
    gpio_set_pulls(p->pin_cts, false, true);
    gpio_set_pulls(p->pin_rts, false, true);

    uart_set_fifo_enabled(p->uart, true);
    port_apply_coding(p);

    // Receive is interrupt-driven: the PL011 FIFO is 32 bytes, which is 320 us at
    // a megabaud, and the main loop can easily stall that long inside tud_task().
    int const irq = (p->uart == uart0) ? UART0_IRQ : UART1_IRQ;
    irq_set_exclusive_handler(irq, (p->uart == uart0) ? uart0_isr : uart1_isr);
    irq_set_enabled(irq, true);
    uart_set_irq_enables(p->uart, true, false);

    port_set_flow(p, false);
}

// How many ring bytes may already go to the line: everything up to the first
// batch whose delay has not expired yet. Undelayed bytes that arrived after
// delayed ones wait together with them - the order on the line is preserved.
static uint32_t port_tx_limit(port_t *p)
{
    while (p->marks_tail != p->marks_head) {
        mark_t const *m = &p->marks[p->marks_tail & MARKS_MASK];
        if (!time_reached(m->ready_at)) {
            // A mark whose position is already behind holds everything not yet
            // sent: bytes after it cannot go out before it.
            return (int32_t)(m->start - p->to_uart.tail) < 0 ? p->to_uart.tail : m->start;
        }
        p->marks_tail++;
    }
    return p->to_uart.head;
}

static void port_clear_to_uart(port_t *p)
{
    ring_clear(&p->to_uart);
    p->marks_tail = p->marks_head;      // the marks point at discarded data
    p->in_frame   = false;
    p->stage_len  = 0;
}

// Send to the line everything that fits in the TX FIFO and whose delay has expired.
// Transmission is blocked for the duration of a BREAK: bytes sent over it would
// be lost anyway.
static void port_tx_task(port_t *p)
{
    if (p->brk_active) {
        if (!p->brk_forever && time_reached(p->brk_until)) {
            hw_clear_bits(&uart_get_hw(p->uart)->lcr_h, UART_UARTLCR_H_BRK_BITS);
            p->brk_active = false;
        } else {
            return;
        }
    }

    uart_hw_t *hw = uart_get_hw(p->uart);
    uint32_t const limit = port_tx_limit(p);

    while (p->to_uart.tail != limit && !(hw->fr & UART_UARTFR_TXFF_BITS)) {
        uint8_t b;
        if (!ring_get(&p->to_uart, &b)) break;
        hw->dr = b;
        p->to_line++;
    }
}

static void port_send_break(port_t *p, uint16_t duration_ms)
{
    if (duration_ms == 0) {                 // CDC: duration 0 - clear BREAK
        hw_clear_bits(&uart_get_hw(p->uart)->lcr_h, UART_UARTLCR_H_BRK_BITS);
        p->brk_active = p->brk_forever = false;
        return;
    }

    hw_set_bits(&uart_get_hw(p->uart)->lcr_h, UART_UARTLCR_H_BRK_BITS);
    p->brk_active  = true;
    p->brk_forever = (duration_ms == 0xFFFF);   // CDC: hold until a separate command
    p->brk_until   = make_timeout_time_ms(duration_ms);
}

//--------------------------------------------------------------------
// USB <-> UART bridge
//--------------------------------------------------------------------

// Delay mark: ring bytes from position start do not go to the line before ready.
// Marks never overtake each other: with jitter or a rule a later one could
// expire before the previous one, but it still goes to the line only after it.
static void port_mark(port_t *p, uint32_t start, absolute_time_t ready)
{
    if (p->marks_head - p->marks_tail >= MARKS_SIZE) return;    // port_usb_rx_task never lets this happen

    if (p->marks_head != p->marks_tail && absolute_time_diff_us(p->last_ready, ready) < 0)
        ready = p->last_ready;

    p->marks[p->marks_head & MARKS_MASK] = (mark_t){ .start = start, .ready_at = ready };
    p->marks_head++;
    p->last_ready = ready;
}

static bool rule_live(rule_t const *r)
{
    return r->id && (!r->times || r->hits < r->times);
}

static bool port_rules_live(port_t const *p)
{
    for (int i = 0; i < RULES_MAX; i++)
        if (rule_live(&p->rules[i])) return true;
    return false;
}

// Start of a frame against the pattern: 1 - matched in full, 0 - matches so far
// but there are too few bytes, -1 - will not match.
static int rule_match(rule_t const *r, uint8_t const *buf, uint32_t len)
{
    uint32_t const n = MIN(len, r->pattern_len);
    for (uint32_t i = 0; i < n; i++)
        if (r->care[i] && buf[i] != r->pattern[i]) return -1;
    return len >= r->pattern_len ? 1 : 0;
}

// Choose a rule for a frame by its held-back start. final - the frame has
// ended, no more bytes will come. Rules are checked in slot order, and the
// first one whose turn has come is applied; skip counts all matching frames,
// even if another rule was applied.
static bool port_frame_decide(port_t *p, bool final)
{
    if (!final) {
        for (int i = 0; i < RULES_MAX; i++) {
            rule_t const *r = &p->rules[i];
            if (rule_live(r) && rule_match(r, p->stage, p->stage_len) == 0) return false;
        }
    }

    rule_t *chosen = NULL;
    for (int i = 0; i < RULES_MAX; i++) {
        rule_t *r = &p->rules[i];
        if (!rule_live(r) || rule_match(r, p->stage, p->stage_len) != 1) continue;
        r->seen++;
        if (r->seen <= r->skip || chosen) continue;
        chosen = r;
    }
    if (chosen) chosen->hits++;

    p->frame_rule = chosen;
    p->frame_decided = true;
    return true;
}

// A frame byte on its way to the ring: first the frame's rule, then random injection.
static void port_emit(port_t *p, uint8_t b)
{
    uint32_t const pos = p->frame_pos++;
    rule_t const *r = p->frame_rule;

    if (r) {
        switch (r->action) {
            case RULE_DELAY:
                // The mark is placed before the first byte of the frame, and the
                // countdown starts at its arrival: a tail arriving later waits for
                // the same mark.
                if (!p->frame_marked) {
                    port_mark(p, p->to_uart.head, delayed_by_us(p->frame_start, (uint64_t)r->arg * 1000u));
                    p->frame_marked = true;
                }
                break;
            case RULE_DROP:
                if (pos >= r->arg && (!r->arg2 || pos - r->arg < r->arg2)) { p->injected_drop++; return; }
                break;
            case RULE_CUT:
                if (pos >= r->arg) { p->injected_drop++; return; }
                break;
            case RULE_CORRUPT:
                if (pos == r->arg) { b ^= (uint8_t)r->arg2; p->injected_corrupt++; }
                break;
        }
    }

    if (rng_hit(&p->rng_bytes, p->drop_ppm)) { p->injected_drop++; return; }
    if (rng_hit(&p->rng_bytes, p->corrupt_ppm)) {
        b ^= (uint8_t)(1u << (rng_next(&p->rng_bytes) & 7u));
        p->injected_corrupt++;
    }
    if (!ring_put(&p->to_uart, b)) p->ovf_to_uart++;
}

static void port_emit_stage(port_t *p)
{
    uint8_t const n = p->stage_len;
    p->stage_len = 0;
    for (uint8_t i = 0; i < n; i++) port_emit(p, p->stage[i]);
}

static void port_frame_byte(port_t *p, uint8_t b)
{
    if (!p->in_frame) {
        p->in_frame      = true;
        p->frame_start   = get_absolute_time();
        p->frame_pos     = 0;
        p->frame_rule    = NULL;
        p->frame_marked  = false;
        p->frame_decided = !port_rules_live(p);
        p->stage_len     = 0;
        p->frames++;
    }

    if (p->frame_decided) {
        port_emit(p, b);
        return;
    }

    // The start of a frame is held back only while it matches the start of some
    // pattern - traffic the rules do not look at goes through without delay.
    p->stage[p->stage_len++] = b;
    if (port_frame_decide(p, p->stage_len == RULE_PATTERN_MAX)) port_emit_stage(p);
}

static void port_frame_end(port_t *p)
{
    if (!p->frame_decided) {
        port_frame_decide(p, true);
        port_emit_stage(p);
    }
    p->in_frame = false;
}

// From CDC into the transmit ring. Read exactly as much as fits: while the
// bytes sit in the TinyUSB FIFO, the host throttles itself, and an application
// writing to the COM port faster than the baud rate allows behaves as it would
// on a real port.
static void port_usb_rx_task(port_t *p)
{
    // A frame ends with a pause on USB. Data waiting in the TinyUSB FIFO while
    // the ring is full does not count as a pause: the host has already sent it.
    absolute_time_t const now = get_absolute_time();
    uint32_t avail = tud_cdc_n_available(p->itf);

    if (p->in_frame && absolute_time_diff_us(p->usb_seen, now) > (int64_t)p->gap_ms * 1000 &&
        ring_space(&p->to_uart) >= RULE_PATTERN_MAX)
        port_frame_end(p);
    if (avail) p->usb_seen = now;

    uint8_t tmp[64];

    for (;; avail = tud_cdc_n_available(p->itf)) {
        // Keep spare room for the held-back start of a frame: it goes into the
        // ring all at once, when it becomes clear what to do with it.
        uint32_t const space = ring_space(&p->to_uart);
        if (!avail || space <= RULE_PATTERN_MAX) return;

        // One read needs at most two marks: one for the batch and one for a new
        // frame with a rule. If there is no room for them, the bytes wait in USB,
        // and the delay can only come out longer than requested.
        bool const jittered = p->delay_ms || p->jitter_ms;
        if ((jittered || port_rules_live(p)) && p->marks_head - p->marks_tail > MARKS_SIZE - 2) return;

        uint32_t const n = tud_cdc_n_read(p->itf, tmp, MIN(MIN(space - RULE_PATTERN_MAX, avail), sizeof(tmp)));
        if (!n) return;

        p->from_usb += n;
        led_activity_until = make_timeout_time_ms(60);

        // The batch mark goes before its bytes: mark positions in the queue must grow.
        if (jittered) {
            uint64_t us = (uint64_t)p->delay_ms * 1000u;
            if (p->jitter_ms) us += rng_next(&p->rng_batch) % (p->jitter_ms * 1000u + 1u);
            port_mark(p, p->to_uart.head, make_timeout_time_us(us));
        }

        for (uint32_t i = 0; i < n; i++) port_frame_byte(p, tmp[i]);
    }
}

// The rule the current frame is looking at may disappear: the frame goes
// through without rules, the held-back start is released at once.
static void port_rules_forget(port_t *p)
{
    p->frame_rule = NULL;
    if (p->in_frame && !p->frame_decided) {
        p->frame_decided = true;
        port_emit_stage(p);
    }
}

static void port_rules_clear(port_t *p)
{
    memset(p->rules, 0, sizeof(p->rules));
    port_rules_forget(p);
}

static void port_usb_tx_task(port_t *p)
{
    // CDC has no "port is open" indication, only DTR - and not everyone sets
    // it: .NET SerialPort, for example, keeps it cleared by default. So we always
    // write to USB, and get rid of garbage accumulated before opening by
    // clearing on the DTR rising edge - for those who do set it.
    if (p->open_pending) {
        p->open_pending = false;
        ring_clear(&p->to_usb);
        tud_cdc_n_write_clear(p->itf);
    }

    if (!tud_mounted()) {
        ring_clear(&p->to_usb);
        return;
    }

    uint8_t tmp[64];

    for (;;) {
        uint32_t const avail = ring_count(&p->to_usb);
        uint32_t const space = tud_cdc_n_write_available(p->itf);
        uint32_t n = MIN(MIN(avail, space), sizeof(tmp));
        if (!n) break;

        for (uint32_t i = 0; i < n; i++) ring_get(&p->to_usb, &tmp[i]);

        uint32_t const written = tud_cdc_n_write(p->itf, tmp, n);
        p->to_usb_cnt += written;
        led_activity_until = make_timeout_time_ms(60);
    }

    tud_cdc_n_write_flush(p->itf);
}

//--------------------------------------------------------------------
// CDC callbacks
//--------------------------------------------------------------------

static bool ctl_banner_pending = false;

void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding)
{
    if (itf > ITF_B) return;            // the control port does not care about speed

    // Windows sends SET_LINE_CODING on every SetCommState, even with no changes,
    // and reconfiguring disables the UART for some fifteen bits and may eat a byte
    // in flight. No reason to pay for that when the format is unchanged.
    if (!memcmp(&ports[itf].coding, coding, sizeof(*coding))) return;

    ports[itf].coding = *coding;
    port_apply_coding(&ports[itf]);
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
    if (itf == ITF_CTL) {
        if (dtr) ctl_banner_pending = true;
        return;
    }
    if (itf > ITF_B) return;

    if (dtr && !ports[itf].dtr) ports[itf].open_pending = true;
    ports[itf].dtr = dtr;
    ports[itf].rts = rts;
}

void tud_cdc_send_break_cb(uint8_t itf, uint16_t duration_ms)
{
    if (itf > ITF_B) return;
    port_send_break(&ports[itf], duration_ms);
}

//--------------------------------------------------------------------
// Jumper self-test
//--------------------------------------------------------------------
// Sends bytes over the line bypassing USB and checks that they arrived. This is
// the only way to tell "the software is silent" from "the jumper is not in",
// and the first thing worth doing after assembly.

typedef struct { bool ok_ab, ok_ba, flow_ab, flow_ba; } selftest_t;

#define SELFTEST_LEN    64
#define SELFTEST_WAIT_MS 200

static bool selftest_leg(port_t *from, port_t *to)
{
    uint8_t pattern[SELFTEST_LEN];
    for (uint16_t i = 0; i < SELFTEST_LEN; i++) pattern[i] = (uint8_t)(i * 7u + 1u);

    port_clear_to_uart(from);
    ring_clear(&to->to_usb);
    if (to->rx_held) port_rx_release(to);
    while (uart_is_readable(to->uart)) (void)uart_getc(to->uart);

    uart_write_blocking(from->uart, pattern, SELFTEST_LEN);

    absolute_time_t const deadline = make_timeout_time_ms(SELFTEST_WAIT_MS);
    while (ring_count(&to->to_usb) < SELFTEST_LEN && !time_reached(deadline)) tud_task();

    if (ring_count(&to->to_usb) < SELFTEST_LEN) return false;

    for (uint16_t i = 0; i < SELFTEST_LEN; i++) {
        uint8_t b;
        ring_get(&to->to_usb, &b);
        if (b != pattern[i]) return false;
    }
    return true;
}

// The RTS -> CTS jumper is checked by level rather than data: both pins are
// taken from the UART for the duration, zero and one are driven on one and
// read back from the other. The input is pulled down, so without the jumper
// a one never arrives.
static bool selftest_flow_wire(port_t *from, port_t *to)
{
    gpio_init(to->pin_cts);
    gpio_pull_down(to->pin_cts);
    gpio_init(from->pin_rts);
    gpio_set_dir(from->pin_rts, GPIO_OUT);

    bool ok = true;
    for (int i = 0; i < 4; i++) {
        bool const level = (i & 1) == 0;
        gpio_put(from->pin_rts, level);
        busy_wait_us(200);
        ok &= gpio_get(to->pin_cts) == level;
    }

    gpio_put(from->pin_rts, false);
    gpio_set_dir(from->pin_rts, GPIO_IN);
    port_set_flow(from, from->flow);    // give the pins back their previous role
    port_set_flow(to, to->flow);
    return ok;
}

//--------------------------------------------------------------------
// Wiring check of GP0-GP8
//--------------------------------------------------------------------
// Selftest checks that a signal gets through, but not that it does not get
// where it should not: a solder bridge between neighbouring pins is invisible
// to it. The wiring check takes all nine pins of the right header from the
// UART and builds a full connection map: each pin in turn drives one with the
// rest pulled down and zero with the rest pulled up, and we see who followed it.

#define WIRE_PINS       9
#define WIRE_MASK       ((1u << WIRE_PINS) - 1u)
#define WIRE_SETTLE_US  3000    // a pull of tens of kilohms into the wire capacitance

// What each of GP0-GP8 should be connected to.
static uint16_t const wire_expected[WIRE_PINS] = {
    1u << 5, 1u << 4, 1u << 7, 1u << 6, 1u << 1, 1u << 0, 1u << 3, 1u << 2, 0,
};

typedef struct {
    uint16_t to_gnd, to_vcc;            // do not follow the pull: shorted to a rail
    uint16_t link_hi[WIRE_PINS];        // who went high after the pin driving one
    uint16_t link_lo[WIRE_PINS];        // who went low after the pin driving zero
} wires_t;

static void wires_all_inputs(bool pull_up)
{
    for (uint p = 0; p < WIRE_PINS; p++) {
        gpio_set_dir(p, GPIO_IN);
        gpio_set_pulls(p, pull_up, !pull_up);
    }
    busy_wait_us(WIRE_SETTLE_US);
}

static uint16_t wires_read(void)
{
    return (uint16_t)(gpio_get_all() & WIRE_MASK);
}

static wires_t wires_probe(void)
{
    wires_t w = { 0 };

    // While the pins are not with the UART, the receiver sees random input and
    // would count line errors and BREAKs. Mask receive interrupts and restore
    // the counters afterwards.
    uint32_t const saved[2][4] = {
        { PORT_A->err_framing, PORT_A->err_parity, PORT_A->err_break, PORT_A->err_overrun },
        { PORT_B->err_framing, PORT_B->err_parity, PORT_B->err_break, PORT_B->err_overrun },
    };
    uart_get_hw(uart0)->imsc = 0;
    uart_get_hw(uart1)->imsc = 0;

    for (uint p = 0; p < WIRE_PINS; p++) gpio_init(p);

    wires_all_inputs(false);
    w.to_vcc = wires_read();
    wires_all_inputs(true);
    w.to_gnd = (uint16_t)(~wires_read() & WIRE_MASK);

    // Do not drive a pin shorted to a rail: an output against ground or supply
    // is a short circuit on the driver.
    uint16_t const stuck = w.to_vcc | w.to_gnd;

    for (uint p = 0; p < WIRE_PINS; p++) {
        if (stuck & (1u << p)) continue;

        wires_all_inputs(false);
        gpio_put(p, true);
        gpio_set_dir(p, GPIO_OUT);
        busy_wait_us(WIRE_SETTLE_US);
        w.link_hi[p] = wires_read() & ~(1u << p);

        wires_all_inputs(true);
        gpio_put(p, false);
        gpio_set_dir(p, GPIO_OUT);
        busy_wait_us(WIRE_SETTLE_US);
        w.link_lo[p] = ~wires_read() & WIRE_MASK & ~(1u << p);

        gpio_set_dir(p, GPIO_IN);
    }

    // Restore the pins: pulled down, as after reset, TX and RX - to the UART,
    // RTS and CTS - according to flow, GP8 - to nobody.
    wires_all_inputs(false);
    for (int i = 0; i < 2; i++) {
        port_t *pt = &ports[i];
        gpio_set_function(pt->pin_tx, GPIO_FUNC_UART);
        gpio_set_function(pt->pin_rx, GPIO_FUNC_UART);
    }
    gpio_set_function(8, GPIO_FUNC_NULL);
    port_set_flow(PORT_A, PORT_A->flow);
    port_set_flow(PORT_B, PORT_B->flow);

    // The lines went high on TX - discard garbage received during the wiring check.
    busy_wait_us(20000);
    for (int i = 0; i < 2; i++) {
        port_t *pt = &ports[i];
        uart_hw_t *hw = uart_get_hw(pt->uart);
        while (!(hw->fr & UART_UARTFR_RXFE_BITS)) (void)hw->dr;
        hw->rsr = 0;
        ring_clear(&pt->to_usb);
        pt->err_framing = saved[i][0];
        pt->err_parity  = saved[i][1];
        pt->err_break   = saved[i][2];
        pt->err_overrun = saved[i][3];
        if (!pt->rx_held) hw->imsc = RX_IRQS;
    }

    return w;
}

static selftest_t selftest_run(void)
{
    cdc_line_coding_t const saved_a = PORT_A->coding;
    cdc_line_coding_t const saved_b = PORT_B->coding;
    cdc_line_coding_t const test = { .bit_rate = 115200, .stop_bits = 0, .parity = 0, .data_bits = 8 };

    PORT_A->coding = PORT_B->coding = test;
    port_apply_coding(PORT_A);
    port_apply_coding(PORT_B);

    selftest_t r = { 0 };
    r.ok_ab = selftest_leg(PORT_A, PORT_B);
    r.ok_ba = selftest_leg(PORT_B, PORT_A);
    r.flow_ab = selftest_flow_wire(PORT_A, PORT_B);
    r.flow_ba = selftest_flow_wire(PORT_B, PORT_A);

    PORT_A->coding = saved_a;
    PORT_B->coding = saved_b;
    port_apply_coding(PORT_A);
    port_apply_coding(PORT_B);

    ring_clear(&PORT_A->to_usb);
    ring_clear(&PORT_B->to_usb);
    return r;
}

//--------------------------------------------------------------------
// Control port
//--------------------------------------------------------------------

// Replies go out regardless of DTR - for the same reason as port data (see
// port_usb_tx_task). Unsolicited output here is the banner and tap lines; what
// tap accumulated in the FIFO while the port was closed is cleared on the DTR
// rising edge before the banner, and commands only come from whoever already
// has the port open.
static void ctl_write(char const *s)
{
    if (!tud_mounted()) return;

    size_t const len = strlen(s);
    size_t off = 0;
    absolute_time_t const deadline = make_timeout_time_ms(200);

    while (off < len && !time_reached(deadline)) {
        uint32_t const space = tud_cdc_n_write_available(ITF_CTL);
        if (space) {
            off += tud_cdc_n_write(ITF_CTL, s + off, (uint32_t)MIN(space, len - off));
            tud_cdc_n_write_flush(ITF_CTL);
        } else {
            tud_task();     // wait for the host to drain it: stat output does not fit the FIFO
        }
    }
}

static void ctl_printf(char const *fmt, ...)
{
    static char line[256];

    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);

    ctl_write(line);
}

//--------------------------------------------------------------------
// Traffic tap
//--------------------------------------------------------------------
// Prints to the control port what went over the line - as the far end received
// it, with line errors and timing. Writes only when the control port FIFO has
// room for a whole line, and one line per main loop pass: the bridge must not
// wait for the terminal. If the terminal cannot keep up, bytes are lost in
// tap_buf, and a separate line reports it.

#define TAP_LINE_BYTES  16
#define TAP_LINE_MAX    200     // 16 bytes with flags, time, pause and direction

static uint64_t tap_last_t;     // end of the last shown byte, 0 - none yet

static inline uint32_t tap_count(port_t const *p) { return p->tap_head - p->tap_tail; }

static inline tap_rec_t const *tap_peek(port_t const *p, uint32_t i)
{
    return &p->tap_buf[(p->tap_tail + i) & TAP_MASK];
}

static void tap_reset(port_t *p)
{
    p->tap_tail = p->tap_head;
    p->tap_skipped_shown = p->tap_skipped;
}

static void tap_enable(port_t *rx, bool on)
{
    if (on && !rx->tap && !port_peer(rx)->tap) tap_last_t = 0;

    // Enable after the reset, disable before it: the interrupt handler must not
    // manage to put into the buffer what the reset would discard or leave hanging.
    if (!on) rx->tap = false;
    tap_reset(rx);
    if (on) rx->tap = true;
}

// Control port mode. In text mode - echo, prompt and tables for a human. In
// JSON mode - no echo, no prompt: exactly one line per command,
// {"ok":true,...} or {"ok":false,"error":"..."}, and tap lines are JSON too.
// Reset to text on the DTR rising edge, i.e. every time the port is opened.
static bool ctl_json;

static char const *port_key(port_t const *p) { return p == PORT_A ? "a" : "b"; }

static int tap_time(char *s, size_t size, uint64_t us)
{
    return snprintf(s, size, "%lu.%06lu", (unsigned long)(us / 1000000u), (unsigned long)(us % 1000000u));
}

static void tap_write(char const *line, int len)
{
    tud_cdc_n_write(ITF_CTL, line, (uint32_t)len);
    tud_cdc_n_write_flush(ITF_CTL);
}

static void tap_task(void)
{
    if (!PORT_A->tap && !PORT_B->tap && !tap_count(PORT_A) && !tap_count(PORT_B)) return;

    if (!tud_mounted()) {
        tap_reset(PORT_A);
        tap_reset(PORT_B);
        return;
    }
    if (tud_cdc_n_write_available(ITF_CTL) < TAP_LINE_MAX) return;

    char line[TAP_LINE_MAX];
    uint64_t const now = time_us_64();

    // First what was lost, so the gap shows up in its place.
    for (int i = 0; i < 2; i++) {
        port_t *p = &ports[i];
        uint32_t const skipped = p->tap_skipped;
        if (skipped == p->tap_skipped_shown) continue;

        unsigned long const n = (unsigned long)(skipped - p->tap_skipped_shown);
        int len;
        if (ctl_json) {
            len = snprintf(line, sizeof(line), "{\"tap\":\"%s>%s\",\"skipped\":%lu}\n",
                           port_key(port_peer(p)), port_key(p), n);
        } else {
            len = tap_time(line, sizeof(line), now);
            len += snprintf(line + len, sizeof(line) - len, " %s>%s %lu bytes not shown: terminal too slow\r\n",
                            port_peer(p)->name, p->name, n);
        }
        p->tap_skipped_shown = skipped;
        tap_write(line, len);
        return;
    }

    // The line starts with the earliest byte of both directions.
    port_t *p = NULL;
    for (int i = 0; i < 2; i++) {
        port_t *q = &ports[i];
        if (tap_count(q) && (!p || tap_peek(q, 0)->t_us < tap_peek(p, 0)->t_us)) p = q;
    }
    if (!p) return;

    // A line ends at 16 bytes, at a pause longer than two characters - that is
    // already the next frame; half a millisecond on top absorbs interrupt jitter -
    // and where the opposite direction cuts in.
    port_t const *peer = port_peer(p);
    uint64_t const peer_t = tap_count(peer) ? tap_peek(peer, 0)->t_us : UINT64_MAX;
    int64_t const gap = 2 * (int64_t)p->char_us + 500;
    uint32_t const avail = tap_count(p);

    uint32_t k = 1;
    while (k < TAP_LINE_BYTES && k < avail) {
        tap_rec_t const *next = tap_peek(p, k);
        if ((int64_t)(next->t_us - tap_peek(p, k - 1)->t_us) > gap || next->t_us > peer_t) break;
        k++;
    }

    // An incomplete line is held back while the frame may continue: the next
    // byte shows up in the buffer no later than 32 bits after it was received.
    tap_rec_t const *last = tap_peek(p, k - 1);
    bool const complete = k == TAP_LINE_BYTES || k < avail || peer_t != UINT64_MAX ||
                          (int64_t)(now - last->t_us) > gap + 32 * (int64_t)p->bit_us + 2000;
    if (!complete) return;

    static char const hex[] = "0123456789ABCDEF";
    tap_rec_t const *first = tap_peek(p, 0);
    int len;

    if (ctl_json) {
        // {"tap":"a>b","t":12.345678,"hex":"0103","flags":".F"} - flags only
        // if there are errors, one character per byte.
        len = snprintf(line, sizeof(line), "{\"tap\":\"%s>%s\",\"t\":", port_key(peer), port_key(p));
        len += tap_time(line + len, sizeof(line) - len, first->t_us);
        len += snprintf(line + len, sizeof(line) - len, ",\"hex\":\"");
        bool flagged = false;
        for (uint32_t i = 0; i < k; i++) {
            tap_rec_t const *r = tap_peek(p, i);
            line[len++] = hex[r->byte >> 4];
            line[len++] = hex[r->byte & 0xF];
            flagged |= r->flags != 0;
        }
        line[len++] = '"';
        if (flagged) {
            len += snprintf(line + len, sizeof(line) - len, ",\"flags\":\"");
            for (uint32_t i = 0; i < k; i++) {
                uint8_t const f = tap_peek(p, i)->flags;
                line[len++] = (f & TAP_BE) ? 'B' : (f & TAP_PE) ? 'P' : (f & TAP_FE) ? 'F' : (f & TAP_OE) ? 'O' : '.';
            }
            line[len++] = '"';
        }
        line[len++] = '}';
        line[len++] = '\n';
    } else {
        // Time and pause since the previous line: "   12.345678 +0.004120 A>B 01 03 ..."
        uint64_t const pause = tap_last_t && first->t_us > tap_last_t ? first->t_us - tap_last_t : 0;
        len = snprintf(line, sizeof(line), "%5lu.%06lu %s%lu.%06lu %s>%s",
                       (unsigned long)(first->t_us / 1000000u), (unsigned long)(first->t_us % 1000000u),
                       tap_last_t ? "+" : " ",
                       (unsigned long)(pause / 1000000u), (unsigned long)(pause % 1000000u),
                       peer->name, p->name);

        for (uint32_t i = 0; i < k; i++) {
            tap_rec_t const *r = tap_peek(p, i);
            line[len++] = ' ';
            line[len++] = hex[r->byte >> 4];
            line[len++] = hex[r->byte & 0xF];
            if (r->flags) {
                line[len++] = '(';
                if (r->flags & TAP_OE)      line[len++] = 'O';
                if (r->flags & TAP_BE)      line[len++] = 'B';
                else if (r->flags & TAP_PE) line[len++] = 'P';
                else if (r->flags & TAP_FE) line[len++] = 'F';
                line[len++] = ')';
            }
        }
        line[len++] = '\r';
        line[len++] = '\n';
    }

    tap_last_t = last->t_us;
    p->tap_tail += k;
    tap_write(line, len);
}

//--------------------------------------------------------------------
// Control port replies
//--------------------------------------------------------------------

static bool ctl_answered;       // the command answered by itself: with data or an error

static void ctl_vformat(char *buf, size_t size, char const *fmt, va_list ap)
{
    vsnprintf(buf, size, fmt, ap);
}

// A message for a human. Silent in JSON mode: a program only needs "ok".
static void ctl_say(char const *fmt, ...)
{
    if (ctl_json) return;

    char line[256];
    va_list ap;
    va_start(ap, fmt);
    ctl_vformat(line, sizeof(line), fmt, ap);
    va_end(ap);
    ctl_write(line);
}

static void ctl_json_string(char const *s)
{
    char buf[300];
    size_t n = 0;

    buf[n++] = '"';
    for (; *s && n < sizeof(buf) - 8; s++) {
        unsigned char const c = (unsigned char)*s;
        if (c == '"' || c == '\\') { buf[n++] = '\\'; buf[n++] = (char)c; }
        else if (c < 0x20)         n += (size_t)snprintf(buf + n, sizeof(buf) - n, "\\u%04x", c);
        else                       buf[n++] = (char)c;
    }
    buf[n++] = '"';
    buf[n] = '\0';
    ctl_write(buf);
}

// Command error: a line of text or {"ok":false,"error":"..."}.
static void ctl_fail(char const *fmt, ...)
{
    char line[256];
    va_list ap;
    va_start(ap, fmt);
    ctl_vformat(line, sizeof(line), fmt, ap);
    va_end(ap);

    ctl_answered = true;
    if (ctl_json) {
        ctl_write("{\"ok\":false,\"error\":");
        ctl_json_string(line);
        ctl_write("}\n");
    } else {
        ctl_write(line);
        ctl_write("\r\n");
    }
}

// Reply with data in JSON mode: {"ok":true, then the fields, then ctl_json_end().
static void ctl_json_begin(void)
{
    ctl_answered = true;
    ctl_write("{\"ok\":true");
}

static void ctl_json_end(void)
{
    ctl_write("}\n");
}

static char const *parity_str(uint8_t parity)
{
    switch (parity) {
        case 1:  return "O";
        case 2:  return "E";
        case 3:  return "M";
        case 4:  return "S";
        default: return "N";
    }
}

static char const *stop_str(uint8_t stop_bits)
{
    return stop_bits == 0 ? "1" : (stop_bits == 1 ? "1.5" : "2");
}

static void ctl_print_cfg(void)
{
    if (ctl_json) {
        ctl_json_begin();
        ctl_printf(",\"cfg\":{\"seed\":%lu", (unsigned long)rng_seed);
        for (int i = 0; i < 2; i++) {
            port_t const *p = &ports[i];
            ctl_printf(",\"%s\":{\"baud\":%lu,\"actual_baud\":%lu,\"data_bits\":%u,\"parity\":\"%s\","
                       "\"stop_bits\":\"%s\",\"dtr\":%s,\"rts\":%s,\"flow\":%s,\"tap\":%s,",
                       port_key(p), (unsigned long)p->coding.bit_rate, (unsigned long)p->actual_baud,
                       p->coding.data_bits, parity_str(p->coding.parity), stop_str(p->coding.stop_bits),
                       p->dtr ? "true" : "false", p->rts ? "true" : "false",
                       p->flow ? "true" : "false", port_peer(p)->tap ? "true" : "false");
            ctl_printf("\"drop_ppm\":%lu,\"corrupt_ppm\":%lu,\"delay_ms\":%lu,\"jitter_ms\":%lu,\"gap_ms\":%lu}",
                       (unsigned long)p->drop_ppm, (unsigned long)p->corrupt_ppm,
                       (unsigned long)p->delay_ms, (unsigned long)p->jitter_ms, (unsigned long)p->gap_ms);
        }
        ctl_write("}");
        ctl_json_end();
        return;
    }

    ctl_printf("port  baud     format  actual   dtr rts  flow  tap\r\n");
    for (int i = 0; i < 2; i++) {
        port_t const *p = &ports[i];
        ctl_printf("  %s   %-8lu %u%s%-4s  %-8lu %u   %u    %-4s  %s\r\n",
                   p->name, (unsigned long)p->coding.bit_rate,
                   p->coding.data_bits, parity_str(p->coding.parity), stop_str(p->coding.stop_bits),
                   (unsigned long)p->actual_baud, p->dtr, p->rts, p->flow ? "on" : "off",
                   port_peer(p)->tap ? "on" : "off");
    }
    ctl_printf("port  drop,ppm  corrupt,ppm  delay,ms  jitter,ms  gap,ms\r\n");
    for (int i = 0; i < 2; i++) {
        port_t const *p = &ports[i];
        ctl_printf("  %s   %-9lu %-12lu %-9lu %-10lu %lu\r\n", p->name,
                   (unsigned long)p->drop_ppm, (unsigned long)p->corrupt_ppm,
                   (unsigned long)p->delay_ms, (unsigned long)p->jitter_ms, (unsigned long)p->gap_ms);
    }
    ctl_printf("seed %lu\r\n", (unsigned long)rng_seed);
}

// stat counters: label for a human, key for JSON and location in port_t.
static struct { char const *text, *key; size_t off; } const stat_rows[] = {
    { "from usb",    "from_usb",    offsetof(port_t, from_usb) },
    { "to line",     "to_line",     offsetof(port_t, to_line) },
    { "from line",   "from_line",   offsetof(port_t, from_line) },
    { "to usb",      "to_usb",      offsetof(port_t, to_usb_cnt) },
    { "framing err", "framing_err", offsetof(port_t, err_framing) },
    { "parity err",  "parity_err",  offsetof(port_t, err_parity) },
    { "break rcvd",  "break_rcvd",  offsetof(port_t, err_break) },
    { "hw overrun",  "hw_overrun",  offsetof(port_t, err_overrun) },
    { "ovf to line", "ovf_to_line", offsetof(port_t, ovf_to_uart) },
    { "ovf to usb",  "ovf_to_usb",  offsetof(port_t, ovf_to_usb) },
    { "flow holds",  "flow_holds",  offsetof(port_t, flow_holds) },
    { "frames",      "frames",      offsetof(port_t, frames) },
    { "dropped",     "dropped",     offsetof(port_t, injected_drop) },
    { "corrupted",   "corrupted",   offsetof(port_t, injected_corrupt) },
};

#define STAT_ROWS   (sizeof(stat_rows) / sizeof(stat_rows[0]))

static uint32_t *stat_field(port_t *p, size_t row)
{
    return (uint32_t *)((char *)p + stat_rows[row].off);
}

static uint32_t port_in_flight(port_t const *p)
{
    return ring_count(&p->to_uart) + ring_count(&p->to_usb);
}

static void ctl_print_stat(void)
{
    if (ctl_json) {
        ctl_json_begin();
        ctl_write(",\"stat\":{");
        for (int i = 0; i < 2; i++) {
            port_t *p = &ports[i];
            ctl_printf("%s\"%s\":{", i ? "," : "", port_key(p));
            for (size_t r = 0; r < STAT_ROWS; r++)
                ctl_printf("\"%s\":%lu,", stat_rows[r].key, (unsigned long)*stat_field(p, r));
            ctl_printf("\"in_flight\":%lu}", (unsigned long)port_in_flight(p));
        }
        ctl_write("}");
        ctl_json_end();
        return;
    }

    ctl_printf("                  port A      port B\r\n");
    for (size_t r = 0; r < STAT_ROWS; r++)
        ctl_printf("%-12s %11lu %11lu\r\n", stat_rows[r].text,
                   (unsigned long)*stat_field(PORT_A, r), (unsigned long)*stat_field(PORT_B, r));
    ctl_printf("in flight    %11lu %11lu   (bytes in ring buffers)\r\n",
               (unsigned long)port_in_flight(PORT_A), (unsigned long)port_in_flight(PORT_B));
}

static void stat_clear(void)
{
    for (int i = 0; i < 2; i++)
        for (size_t r = 0; r < STAT_ROWS; r++) *stat_field(&ports[i], r) = 0;
    err_total_seen = 0;
}

static void ctl_print_help(void)
{
    // The help text is longer than the ctl_printf buffer, so it is written as is.
    ctl_write(
        "help                 this help\r\n"
        "info                 firmware version and board serial number\r\n"
        "stat                 counters of both ports\r\n"
        "cfg                  port and fault injection settings\r\n"
        "clear                reset the counters\r\n"
        "defaults             turn off fault injection, rules, flow and tap\r\n"
        "selftest             send bytes over the line and check the jumpers\r\n"
        "wires                wiring check of GP0-GP8: opens and shorts\r\n"
        "\r\n"
        "drop a|b|both <ppm>     lose bytes on the way to the line, 1000000 = all\r\n"
        "corrupt a|b|both <ppm>  flip a random bit in a byte\r\n"
        "delay a|b|both <ms>     hold written data before the line\r\n"
        "jitter a|b|both <ms>    plus a random extra from zero up to this much\r\n"
        "seed <n>                same random faults on the same bytes\r\n"
        "\r\n"
        "rule a|b [match <hex>] [skip <n>] [times <n>|always] <action>\r\n"
        "    action: delay <ms> | drop [<from byte> [<count>]] | corrupt <byte> [<xor>] | cut <n>\r\n"
        "    faults by frame: match 0103.. - frames starting with 01 03 and any byte\r\n"
        "rules                   list the rules\r\n"
        "rules clear             delete all; rule del <id> - delete one\r\n"
        "gap a|b|both <ms>       USB pause that separates frames, default 5\r\n"
        "\r\n"
        "break a|b <ms>          assert BREAK for the given time\r\n"
        "flow a|b|both on|off    RTS/CTS, needs jumpers GP3-GP6 and GP7-GP2\r\n"
        "tap a|b|both on|off     show here what the port sent to the line\r\n"
        "mode json|text          replies as one line of JSON, for programs\r\n"
        "led on|off              LED\r\n"
        "bootsel                 enter BOOTSEL for reflashing\r\n"
        "reset                   reboot the board\r\n");
}

//--------------------------------------------------------------------
// Argument parsing
//--------------------------------------------------------------------

static char *ctl_next(void) { return strtok(NULL, " \t"); }

static port_t *ctl_port_arg(char const *arg)
{
    if (!arg || arg[1]) return NULL;
    if (arg[0] == 'a' || arg[0] == 'A') return PORT_A;
    if (arg[0] == 'b' || arg[0] == 'B') return PORT_B;
    return NULL;
}

// a, b or both: fills out and returns how many ports were named.
static int ctl_ports_arg(char const *arg, port_t *out[2])
{
    if (arg && !strcmp(arg, "both")) {
        out[0] = PORT_A;
        out[1] = PORT_B;
        return 2;
    }
    out[0] = ctl_port_arg(arg);
    return out[0] ? 1 : 0;
}

static int ctl_onoff_arg(char const *arg)
{
    if (arg && !strcmp(arg, "on"))  return 1;
    if (arg && !strcmp(arg, "off")) return 0;
    return -1;
}

// An integer with no trailing garbage: "12x" is an error, not 12. base 0 also accepts 0x.
static bool ctl_u32_arg(char const *arg, uint32_t max, int base, uint32_t *out)
{
    if (!arg || !*arg || *arg == '-') return false;
    char *end;
    unsigned long const v = strtoul(arg, &end, base);
    if (*end || v > max) return false;
    *out = (uint32_t)v;
    return true;
}

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Pattern: pairs of hex digits, ".." - any byte. "0103..10" - 01 03, anything, 10.
static bool ctl_pattern_arg(char const *arg, rule_t *r)
{
    size_t const len = arg ? strlen(arg) : 0;
    if (!len || len % 2 || len / 2 > RULE_PATTERN_MAX) return false;

    for (size_t i = 0; i < len / 2; i++) {
        char const hi = arg[2 * i], lo = arg[2 * i + 1];
        if (hi == '.' && lo == '.') {
            r->care[i] = 0;
            r->pattern[i] = 0;
            continue;
        }
        int const h = hex_digit(hi), l = hex_digit(lo);
        if (h < 0 || l < 0) return false;
        r->pattern[i] = (uint8_t)(h << 4 | l);
        r->care[i] = 1;
    }
    r->pattern_len = (uint8_t)(len / 2);
    return true;
}

static void rule_pattern_str(rule_t const *r, char *buf)
{
    static char const hex[] = "0123456789ABCDEF";
    for (uint8_t i = 0; i < r->pattern_len; i++) {
        buf[2 * i]     = r->care[i] ? hex[r->pattern[i] >> 4] : '.';
        buf[2 * i + 1] = r->care[i] ? hex[r->pattern[i] & 0xF] : '.';
    }
    buf[2 * r->pattern_len] = '\0';
}

static uint16_t rule_next_id = 1;

//--------------------------------------------------------------------
// Rules
//--------------------------------------------------------------------

static void ctl_print_rule_text(port_t const *p, rule_t const *r)
{
    char pat[2 * RULE_PATTERN_MAX + 1];
    rule_pattern_str(r, pat);

    char what[64];
    switch (r->action) {
        case RULE_DELAY:   snprintf(what, sizeof(what), "delay %lu ms", (unsigned long)r->arg); break;
        case RULE_CUT:     snprintf(what, sizeof(what), "cut: keep %lu bytes", (unsigned long)r->arg); break;
        case RULE_CORRUPT: snprintf(what, sizeof(what), "corrupt byte %lu ^ 0x%02lX",
                                    (unsigned long)r->arg, (unsigned long)r->arg2); break;
        case RULE_DROP:
            if (!r->arg && !r->arg2) snprintf(what, sizeof(what), "drop: whole frame");
            else if (!r->arg2)       snprintf(what, sizeof(what), "drop: from byte %lu to the end", (unsigned long)r->arg);
            else                     snprintf(what, sizeof(what), "drop: %lu bytes from %lu",
                                              (unsigned long)r->arg2, (unsigned long)r->arg);
            break;
    }

    char times[24];
    if (r->times) snprintf(times, sizeof(times), "times %lu", (unsigned long)r->times);
    else          snprintf(times, sizeof(times), "always");

    ctl_printf("#%u  port %s  %s  skip %lu  %s  %s  - seen %lu, applied %lu%s\r\n",
               r->id, p->name, r->pattern_len ? pat : "any frame", (unsigned long)r->skip, times, what,
               (unsigned long)r->seen, (unsigned long)r->hits, rule_live(r) ? "" : ", done");
}

static void ctl_print_rule_json(port_t const *p, rule_t const *r)
{
    char pat[2 * RULE_PATTERN_MAX + 1];
    rule_pattern_str(r, pat);

    ctl_printf("{\"id\":%u,\"port\":\"%s\",", r->id, port_key(p));
    if (r->pattern_len) ctl_printf("\"match\":\"%s\",", pat);
    else                ctl_write("\"match\":null,");
    ctl_printf("\"skip\":%lu,\"times\":%lu,\"seen\":%lu,\"hits\":%lu,\"done\":%s,",
               (unsigned long)r->skip, (unsigned long)r->times, (unsigned long)r->seen,
               (unsigned long)r->hits, rule_live(r) ? "false" : "true");
    switch (r->action) {
        case RULE_DELAY:   ctl_printf("\"action\":\"delay\",\"ms\":%lu}", (unsigned long)r->arg); break;
        case RULE_CUT:     ctl_printf("\"action\":\"cut\",\"keep\":%lu}", (unsigned long)r->arg); break;
        case RULE_CORRUPT: ctl_printf("\"action\":\"corrupt\",\"offset\":%lu,\"xor\":%lu}",
                                      (unsigned long)r->arg, (unsigned long)r->arg2); break;
        case RULE_DROP:    ctl_printf("\"action\":\"drop\",\"offset\":%lu,\"count\":%lu}",
                                      (unsigned long)r->arg, (unsigned long)r->arg2); break;
    }
}

static void ctl_print_rules(void)
{
    if (ctl_json) {
        ctl_json_begin();
        ctl_write(",\"rules\":[");
        bool first = true;
        for (int i = 0; i < 2; i++) {
            for (int k = 0; k < RULES_MAX; k++) {
                rule_t const *r = &ports[i].rules[k];
                if (!r->id) continue;
                if (!first) ctl_write(",");
                ctl_print_rule_json(&ports[i], r);
                first = false;
            }
        }
        ctl_write("]");
        ctl_json_end();
        return;
    }

    bool any = false;
    for (int i = 0; i < 2; i++) {
        for (int k = 0; k < RULES_MAX; k++) {
            rule_t const *r = &ports[i].rules[k];
            if (!r->id) continue;
            ctl_print_rule_text(&ports[i], r);
            any = true;
        }
    }
    if (!any) ctl_printf("no rules\r\n");
}

// rule a|b [match <hex>] [skip <n>] [times <n>|always] <action> <arguments>
static void ctl_rule_add(port_t *p)
{
    rule_t r = { .times = 1 };
    bool have_action = false;
    char *tok;

    while (!have_action && (tok = ctl_next())) {
        if (!strcmp(tok, "match")) {
            if (!ctl_pattern_arg(ctl_next(), &r)) {
                ctl_fail("match: hex bytes back to back, up to %d, '..' - any byte: match 0103..10", RULE_PATTERN_MAX);
                return;
            }
        } else if (!strcmp(tok, "skip")) {
            if (!ctl_u32_arg(ctl_next(), UINT32_MAX, 10, &r.skip)) { ctl_fail("skip: how many frames to skip"); return; }
        } else if (!strcmp(tok, "times")) {
            if (!ctl_u32_arg(ctl_next(), UINT32_MAX, 10, &r.times) || !r.times) {
                ctl_fail("times: how many times to apply, from 1; no limit - always");
                return;
            }
        } else if (!strcmp(tok, "always")) {
            r.times = 0;
        } else if (!strcmp(tok, "delay")) {
            r.action = RULE_DELAY;
            if (!ctl_u32_arg(ctl_next(), INJECT_MS_MAX, 10, &r.arg)) { ctl_fail("delay: ms, up to %u", INJECT_MS_MAX); return; }
            have_action = true;
        } else if (!strcmp(tok, "drop")) {
            r.action = RULE_DROP;
            char const *off = ctl_next();
            if (off && !ctl_u32_arg(off, UINT32_MAX, 10, &r.arg)) { ctl_fail("drop: from which byte, from 0"); return; }
            char const *cnt = off ? ctl_next() : NULL;
            if (cnt && (!ctl_u32_arg(cnt, UINT32_MAX, 10, &r.arg2) || !r.arg2)) { ctl_fail("drop: how many bytes, from 1"); return; }
            have_action = true;
        } else if (!strcmp(tok, "corrupt")) {
            r.action = RULE_CORRUPT;
            r.arg2 = 0x01;
            if (!ctl_u32_arg(ctl_next(), UINT32_MAX, 10, &r.arg)) { ctl_fail("corrupt: byte index in the frame, from 0"); return; }
            char const *mask = ctl_next();
            if (mask && (!ctl_u32_arg(mask, 0xFF, 0, &r.arg2) || !r.arg2)) { ctl_fail("corrupt: xor mask, 1..255 or 0x01..0xFF"); return; }
            have_action = true;
        } else if (!strcmp(tok, "cut")) {
            r.action = RULE_CUT;
            if (!ctl_u32_arg(ctl_next(), UINT32_MAX, 10, &r.arg)) { ctl_fail("cut: how many bytes of the frame to keep"); return; }
            have_action = true;
        } else {
            ctl_fail("unknown '%s' in rule, see help", tok);
            return;
        }
    }

    if (!have_action) { ctl_fail("an action is required: delay, drop, corrupt or cut"); return; }
    if ((tok = ctl_next())) { ctl_fail("extra text at the end of the rule: '%s'", tok); return; }

    rule_t *slot = NULL;
    for (int k = 0; k < RULES_MAX && !slot; k++)
        if (!p->rules[k].id) slot = &p->rules[k];
    if (!slot) { ctl_fail("port %s already has %d rules: rules clear or rule del <id>", p->name, RULES_MAX); return; }

    r.id = rule_next_id++;
    if (!rule_next_id) rule_next_id = 1;
    *slot = r;

    if (ctl_json) {
        ctl_json_begin();
        ctl_printf(",\"id\":%u", r.id);
        ctl_json_end();
    } else {
        ctl_print_rule_text(p, slot);
    }
}

static void ctl_rule_del(char const *arg)
{
    uint32_t id;
    if (!ctl_u32_arg(arg, UINT16_MAX, 10, &id) || !id) { ctl_fail("usage: rule del <id>"); return; }

    for (int i = 0; i < 2; i++) {
        for (int k = 0; k < RULES_MAX; k++) {
            rule_t *r = &ports[i].rules[k];
            if (r->id != id) continue;
            if (ports[i].frame_rule == r) port_rules_forget(&ports[i]);
            memset(r, 0, sizeof(*r));
            ctl_say("rule #%lu deleted\r\n", (unsigned long)id);
            return;
        }
    }
    ctl_fail("no rule #%lu", (unsigned long)id);
}

//--------------------------------------------------------------------
// Self-tests
//--------------------------------------------------------------------

static void ctl_selftest(void)
{
    ctl_say("sending %u bytes both ways at 115200 8N1...\r\n", SELFTEST_LEN);
    selftest_t const r = selftest_run();

    if (ctl_json) {
        ctl_json_begin();
        ctl_printf(",\"selftest\":{\"a_to_b\":%s,\"b_to_a\":%s,\"rts_a_to_cts_b\":%s,\"rts_b_to_cts_a\":%s}",
                   r.ok_ab ? "true" : "false", r.ok_ba ? "true" : "false",
                   r.flow_ab ? "true" : "false", r.flow_ba ? "true" : "false");
        ctl_json_end();
        return;
    }

    ctl_printf("A -> B  %s   (GP0 to GP5)\r\n", r.ok_ab ? "ok" : "NO LINK");
    ctl_printf("B -> A  %s   (GP4 to GP1)\r\n", r.ok_ba ? "ok" : "NO LINK");
    if (!r.ok_ab || !r.ok_ba) ctl_printf("check the jumpers and that the ports are not busy with traffic\r\n");
    ctl_printf("RTS A -> CTS B  %s   (GP3 to GP6, needed for flow only)\r\n", r.flow_ab ? "ok" : "no");
    ctl_printf("RTS B -> CTS A  %s   (GP7 to GP2, needed for flow only)\r\n", r.flow_ba ? "ok" : "no");
}

// A wiring check finding: a line in text mode, an element of the faults array in JSON.
static void wires_fault(bool *first, char const *kind, int pin_a, int pin_b, char const *text)
{
    if (ctl_json) {
        ctl_printf("%s{\"kind\":\"%s\",\"pins\":[%d", *first ? "" : ",", kind, pin_a);
        if (pin_b >= 0) ctl_printf(",%d", pin_b);
        ctl_write("]}");
    } else if (pin_b >= 0) {
        ctl_printf("GP%d - GP%d  %s\r\n", pin_a, pin_b, text);
    } else {
        ctl_printf("GP%d        %s\r\n", pin_a, text);
    }
    *first = false;
}

// Wiring check result: one line per expected pair and per finding.
// The last line is "result: ok" or "result: N errors".
static void ctl_wires(void)
{
    ctl_say("wiring check of GP0-GP8: opens and shorts, the pins are taken from the UART for 0.1 s\r\n");
    wires_t const w = wires_probe();
    unsigned errors = 0;
    bool first = true;

    if (ctl_json) {
        ctl_json_begin();
        ctl_write(",\"wires\":{\"faults\":[");
    }

    for (uint p = 0; p < WIRE_PINS; p++) {
        if (w.to_gnd & (1u << p)) { wires_fault(&first, "gnd", (int)p, -1, "SHORTED TO GND"); errors++; }
        if (w.to_vcc & (1u << p)) { wires_fault(&first, "vcc", (int)p, -1, "SHORTED TO 3V3"); errors++; }
    }

    // A connection counts as reliable only if a pin follows the other at both
    // levels and in both directions; following only some of the time means a
    // flaky contact or resistance in the circuit.
    for (uint a = 0; a < WIRE_PINS; a++) {
        for (uint b = a + 1; b < WIRE_PINS; b++) {
            uint16_t const ab = 1u << b, ba = 1u << a;
            unsigned const seen = !!(w.link_hi[a] & ab) + !!(w.link_lo[a] & ab) +
                                  !!(w.link_hi[b] & ba) + !!(w.link_lo[b] & ba);
            bool const expected = wire_expected[a] & ab;
            bool const stuck = (w.to_gnd | w.to_vcc) & (ab | ba);

            if (expected) {
                if (stuck)          wires_fault(&first, "untestable", (int)a, (int)b, "cannot check: pin shorted to a rail");
                else if (seen == 4) { if (!ctl_json) ctl_printf("GP%u - GP%u  ok\r\n", a, b); continue; }
                else if (seen == 0) wires_fault(&first, "open", (int)a, (int)b, "OPEN");
                else                wires_fault(&first, "flaky", (int)a, (int)b, "FLAKY CONTACT");
                errors++;
            } else if (seen) {
                wires_fault(&first, "short", (int)a, (int)b, seen < 4 ? "SHORT (partial)" : "SHORT");
                errors++;
            }
        }
    }

    if (ctl_json) {
        ctl_printf("],\"ok\":%s}", errors ? "false" : "true");
        ctl_json_end();
        return;
    }

    if (!(w.to_gnd & (1u << 8)) && !(w.to_vcc & (1u << 8)) && !w.link_hi[8] && !w.link_lo[8])
        ctl_printf("GP8        free, ok\r\n");

    if (errors) ctl_printf("result: %u errors\r\n", errors);
    else        ctl_printf("result: ok\r\n");
}

//--------------------------------------------------------------------
// Commands
//--------------------------------------------------------------------

static void inject_defaults(void)
{
    for (int i = 0; i < 2; i++) {
        port_t *p = &ports[i];
        p->drop_ppm = p->corrupt_ppm = p->delay_ms = p->jitter_ms = 0;
        p->gap_ms = GAP_MS_DEFAULT;
        port_rules_clear(p);
        port_set_flow(p, false);
        tap_enable(p, false);
    }
}

static void ctl_exec(char *line)
{
    char *cmd = strtok(line, " \t");
    if (!cmd) return;

    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
        if (ctl_json) ctl_fail("help is available in text mode only");
        else          ctl_print_help();
    } else if (!strcmp(cmd, "info")) {
        char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
        pico_get_unique_board_id_string(id, sizeof(id));
        if (ctl_json) {
            ctl_json_begin();
            ctl_printf(",\"version\":\"" FW_VERSION "\",\"board\":\"%s\"", id);
            ctl_json_end();
        } else {
            ctl_printf("usbcomcross " FW_VERSION ", board %s\r\n", id);
        }
    } else if (!strcmp(cmd, "mode")) {
        char const *val = ctl_next();
        if (val && !strcmp(val, "json"))      ctl_json = true;
        else if (val && !strcmp(val, "text")) ctl_json = false;
        else { ctl_fail("usage: mode json|text"); return; }
        ctl_say("text mode\r\n");
    } else if (!strcmp(cmd, "stat")) {
        ctl_print_stat();
    } else if (!strcmp(cmd, "cfg")) {
        ctl_print_cfg();
    } else if (!strcmp(cmd, "clear")) {
        stat_clear();
        ctl_say("counters cleared\r\n");
    } else if (!strcmp(cmd, "defaults")) {
        inject_defaults();
        ctl_say("fault injection, rules, flow and tap off, gap %u ms\r\n", GAP_MS_DEFAULT);
    } else if (!strcmp(cmd, "wires")) {
        ctl_wires();
    } else if (!strcmp(cmd, "selftest")) {
        ctl_selftest();
    } else if (!strcmp(cmd, "seed")) {
        uint32_t seed;
        if (!ctl_u32_arg(ctl_next(), UINT32_MAX, 10, &seed)) { ctl_fail("usage: seed <n>, from 0 to 4294967295"); return; }
        ports_seed(seed);
        ctl_say("seed %lu: generators of both ports reset\r\n", (unsigned long)seed);
    } else if (!strcmp(cmd, "drop") || !strcmp(cmd, "corrupt")) {
        port_t *list[2];
        int const n = ctl_ports_arg(ctl_next(), list);
        uint32_t ppm;
        if (!n || !ctl_u32_arg(ctl_next(), 1000000u, 10, &ppm)) { ctl_fail("usage: %s a|b|both <ppm>, up to 1000000", cmd); return; }

        for (int i = 0; i < n; i++) {
            if (!strcmp(cmd, "drop")) list[i]->drop_ppm = ppm;
            else                      list[i]->corrupt_ppm = ppm;
            ctl_say("port %s: %s = %lu ppm\r\n", list[i]->name, cmd, (unsigned long)ppm);
        }
    } else if (!strcmp(cmd, "delay") || !strcmp(cmd, "jitter")) {
        port_t *list[2];
        int const n = ctl_ports_arg(ctl_next(), list);
        uint32_t ms;
        if (!n || !ctl_u32_arg(ctl_next(), INJECT_MS_MAX, 10, &ms)) { ctl_fail("usage: %s a|b|both <ms>, up to %u", cmd, INJECT_MS_MAX); return; }

        // Batches already delayed are not affected by the new value: they go out
        // on their own schedule.
        for (int i = 0; i < n; i++) {
            if (!strcmp(cmd, "delay")) list[i]->delay_ms = ms;
            else                       list[i]->jitter_ms = ms;
            ctl_say("port %s: %s = %lu ms\r\n", list[i]->name, cmd, (unsigned long)ms);
        }
    } else if (!strcmp(cmd, "gap")) {
        port_t *list[2];
        int const n = ctl_ports_arg(ctl_next(), list);
        uint32_t ms;
        if (!n || !ctl_u32_arg(ctl_next(), GAP_MS_MAX, 10, &ms) || !ms) { ctl_fail("usage: gap a|b|both <ms>, from 1 to %u", GAP_MS_MAX); return; }
        for (int i = 0; i < n; i++) {
            list[i]->gap_ms = ms;
            ctl_say("port %s: frames are separated by a USB pause of %lu ms or more\r\n", list[i]->name, (unsigned long)ms);
        }
    } else if (!strcmp(cmd, "rule")) {
        char const *arg = ctl_next();
        if (arg && !strcmp(arg, "del")) { ctl_rule_del(ctl_next()); return; }
        port_t *p = ctl_port_arg(arg);
        if (!p) { ctl_fail("usage: rule a|b [match <hex>] [skip <n>] [times <n>|always] <action>, see help"); return; }
        ctl_rule_add(p);
    } else if (!strcmp(cmd, "rules")) {
        char const *arg = ctl_next();
        if (!arg) {
            ctl_print_rules();
        } else if (!strcmp(arg, "clear")) {
            port_rules_clear(PORT_A);
            port_rules_clear(PORT_B);
            ctl_say("rules deleted\r\n");
        } else {
            ctl_fail("usage: rules or rules clear");
        }
    } else if (!strcmp(cmd, "break")) {
        port_t *p = ctl_port_arg(ctl_next());
        char const *val = ctl_next();
        uint32_t ms = 10;
        if (!p || (val && !ctl_u32_arg(val, 0xFFFF, 10, &ms))) { ctl_fail("usage: break a|b <ms>, up to 65535"); return; }

        port_send_break(p, (uint16_t)ms);
        ctl_say("port %s: BREAK for %lu ms\r\n", p->name, (unsigned long)ms);
    } else if (!strcmp(cmd, "flow")) {
        port_t *list[2];
        int const n  = ctl_ports_arg(ctl_next(), list);
        int const on = ctl_onoff_arg(ctl_next());
        if (!n || on < 0) { ctl_fail("usage: flow a|b|both on|off"); return; }

        for (int i = 0; i < n; i++) {
            port_set_flow(list[i], on);
            ctl_say("port %s: RTS/CTS %s\r\n", list[i]->name, on ? "on" : "off");
        }
        // Flow control works only when it is enabled on both ends:
        // the CTS of one port listens to the RTS of the other.
        if (PORT_A->flow != PORT_B->flow)
            ctl_say("flow is off on port %s: its RTS is not asserted and its CTS is ignored\r\n",
                    PORT_A->flow ? "B" : "A");
    } else if (!strcmp(cmd, "tap")) {
        port_t *list[2];
        int const n  = ctl_ports_arg(ctl_next(), list);
        int const on = ctl_onoff_arg(ctl_next());
        if (!n || on < 0) { ctl_fail("usage: tap a|b|both on|off"); return; }

        // Captured by the receiver at the other end: this shows what actually
        // came over the line, together with framing errors and BREAK.
        for (int i = 0; i < n; i++) {
            tap_enable(port_peer(list[i]), on);
            ctl_say("tap %s>%s %s\r\n", list[i]->name, port_peer(list[i])->name, on ? "on" : "off");
        }
        if (on)
            ctl_say("seconds since board start, +pause since the previous line, direction, bytes;\r\n"
                    "(F) framing error, (P) parity error, (B) BREAK, (O) receiver FIFO overrun\r\n");
    } else if (!strcmp(cmd, "led")) {
        int const on = ctl_onoff_arg(ctl_next());
        if (on < 0) { ctl_fail("usage: led on|off"); return; }
        led_enabled = on;
        if (!led_enabled) led_set(0, 0, 0);
        ctl_say("LED %s\r\n", led_enabled ? "on" : "off");
    } else if (!strcmp(cmd, "bootsel") || !strcmp(cmd, "reset")) {
        bool const boot = !strcmp(cmd, "bootsel");
        if (ctl_json) { ctl_json_begin(); ctl_json_end(); }
        else          ctl_say(boot ? "entering BOOTSEL\r\n" : "rebooting\r\n");
        // Reply to the host first, then a clean disconnect from the bus: without
        // the pause the host may miss the departure and not enumerate the device
        // that appears in its place - Windows then shows Device Descriptor
        // Request Failed.
        for (int i = 0; i < 10; i++) { tud_task(); sleep_ms(5); }
        tud_disconnect();
        sleep_ms(300);
        if (boot) {
            led_set(0, 0, 0);
            reset_usb_boot(0, 0);
        } else {
            watchdog_reboot(0, 0, 10);
        }
    } else {
        ctl_fail("unknown command '%s', see help", cmd);
    }
}

static void ctl_banner(void)
{
    char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    pico_get_unique_board_id_string(id, sizeof(id));

    ctl_printf("\r\nusbcomcross " FW_VERSION "   board %s\r\n", id);
    ctl_printf("port A = UART0 (GP0/GP1), port B = UART1 (GP4/GP5), jumpers GP0-GP5 and GP4-GP1\r\n");
    ctl_printf("for flow also GP3-GP6 and GP7-GP2\r\n");
    ctl_printf("help - list of commands, mode json - replies for programs\r\n> ");
}

static void ctl_task(void)
{
    static char line[160];
    static size_t len = 0;

    if (ctl_banner_pending) {
        ctl_banner_pending = false;
        len = 0;
        ctl_json = false;
        // While the port was closed, old tap lines may have piled up in the FIFO.
        tud_cdc_n_write_clear(ITF_CTL);
        tap_reset(PORT_A);
        tap_reset(PORT_B);
        ctl_banner();
    }

    while (tud_cdc_n_available(ITF_CTL)) {
        int32_t const c = tud_cdc_n_read_char(ITF_CTL);
        if (c < 0) break;

        if (c == '\r' || c == '\n') {
            if (!ctl_json) ctl_write("\r\n");
            line[len] = '\0';
            if (len) {
                ctl_answered = false;
                ctl_exec(line);
                // A command with no data in its reply: in JSON mode "ok" is enough. The
                // mode is checked after the command: mode json already replies in JSON,
                // mode text already in text.
                if (ctl_json && !ctl_answered) ctl_write("{\"ok\":true}\n");
            }
            len = 0;
            if (!ctl_json) ctl_write("> ");
        } else if (c == '\b' || c == 0x7F) {
            if (len) {
                len--;
                if (!ctl_json) ctl_write("\b \b");
            }
        } else if (c >= ' ' && len < sizeof(line) - 1) {
            line[len++] = (char)c;
            if (!ctl_json) {
                char const echo[2] = { (char)c, '\0' };
                ctl_write(echo);
            }
        }
    }
}

//--------------------------------------------------------------------
// BOOT button
//--------------------------------------------------------------------
// There is no separate button on the board, and BOOTSEL sits on the flash's
// QSPI_SS line: to read it, the pin has to be released for the moment of polling
// and XIP kept away from the flash - hence the disabled interrupts and the
// whole function in RAM.

static bool __no_inline_not_in_flash_func(bootsel_pressed)(void)
{
    uint const CS_PIN_INDEX = 1;

    uint32_t const flags = save_and_disable_interrupts();

    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_LOW << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    for (volatile int i = 0; i < 1000; ++i) continue;    // let the line settle

    bool const pressed = !(sio_hw->gpio_hi_in & (1u << CS_PIN_INDEX));

    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_NORMAL << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    restore_interrupts(flags);
    return pressed;
}

static void button_task(void)
{
    static absolute_time_t next_poll;
    static absolute_time_t down_since;
    static bool was_down = false;
    static bool armed    = false;

    if (!time_reached(next_poll)) return;
    next_poll = make_timeout_time_ms(BTN_POLL_MS);

    bool const down = bootsel_pressed();

    // BOOTSEL is entered by holding this same button while applying power, and it
    // stays held for a while after. If the button were not armed by a release, a
    // freshly flashed board would see the hold and go straight back into BOOTSEL.
    if (!armed) {
        if (!down) armed = true;
        return;
    }

    if (down && !was_down) {
        down_since = get_absolute_time();
    } else if (down && was_down &&
               absolute_time_diff_us(down_since, get_absolute_time()) > BTN_BOOTSEL_MS * 1000) {
        led_set(0, 0, 0);       // nobody will turn the LED off from BOOTSEL
        reset_usb_boot(0, 0);
    } else if (!down && was_down) {
        // Short press: the same self-test as the command, but without a host -
        // the result is shown on the LED.
        selftest_t const r = selftest_run();
        for (int i = 0; i < 3; i++) {
            led_set(r.ok_ab && r.ok_ba ? 0 : 32, r.ok_ab && r.ok_ba ? 24 : 0, 0);
            sleep_ms(120);
            led_set(0, 0, 0);
            sleep_ms(120);
        }
    }

    was_down = down;
}

//--------------------------------------------------------------------
// LED
//--------------------------------------------------------------------

static void led_init(void)
{
    uint const offset = pio_add_program(pio0, &ws2812_program);
    ws2812_program_init(pio0, 0, offset, PIN_WS2812, 800000, false);
}

static void led_set(uint8_t r, uint8_t g, uint8_t b)
{
    uint32_t const grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | (uint32_t)b;
    pio_sm_put_blocking(pio0, 0, grb << 8u);
}

static void led_task(void)
{
    static absolute_time_t next;
    if (!time_reached(next)) return;
    next = make_timeout_time_ms(25);

    if (!led_enabled) return;

    uint32_t const errs = PORT_A->err_framing + PORT_A->err_parity + PORT_A->err_break +
                          PORT_A->err_overrun + PORT_A->ovf_to_usb + PORT_A->ovf_to_uart +
                          PORT_B->err_framing + PORT_B->err_parity + PORT_B->err_break +
                          PORT_B->err_overrun + PORT_B->ovf_to_usb + PORT_B->ovf_to_uart;
    if (errs != err_total_seen) {
        err_total_seen = errs;
        led_error_until = make_timeout_time_ms(300);
    }

    if (!tud_mounted())                     led_set(20, 12,  0);     // yellow: host has not set us up yet
    else if (!time_reached(led_error_until)) led_set(32,  0,  0);    // red: error on the line
    else if (!time_reached(led_activity_until)) led_set(0, 12, 20);  // light blue: traffic
    else                                    led_set( 0,  8,  0);     // green: idle
}

//--------------------------------------------------------------------

int main(void)
{
    led_init();
    led_set(20, 20, 20);        // white flash: firmware started

    port_init(PORT_A, "A", uart0, ITF_A, PIN_A_TX, PIN_A_RX, PIN_A_CTS, PIN_A_RTS);
    port_init(PORT_B, "B", uart1, ITF_B, PIN_B_TX, PIN_B_RX, PIN_B_CTS, PIN_B_RTS);

    // Without seed the faults differ from run to run; for identical ones use
    // the seed command.
    ports_seed(time_us_32());

    // Until port B is up, its TX is an input pulled down, and receiver A on the
    // same wire manages to receive a BREAK: the host would get a spurious zero
    // byte after every reboot. Let the lines come up and start from scratch.
    sleep_ms(10);
    for (int i = 0; i < 2; i++) {
        port_t *p = &ports[i];
        ring_clear(&p->to_usb);
        p->from_line = 0;
        p->err_framing = p->err_parity = p->err_break = p->err_overrun = 0;
    }

    tusb_init();

    while (true) {
        tud_task();

        port_usb_rx_task(PORT_A);
        port_usb_rx_task(PORT_B);
        port_tx_task(PORT_A);
        port_tx_task(PORT_B);
        port_usb_tx_task(PORT_A);
        port_usb_tx_task(PORT_B);
        port_rx_flow_task(PORT_A);
        port_rx_flow_task(PORT_B);

        ctl_task();
        tap_task();
        button_task();
        led_task();
    }
}
