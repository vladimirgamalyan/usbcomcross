#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#ifndef CFG_TUSB_MCU
#error "CFG_TUSB_MCU must come from pico-sdk"
#endif

#define CFG_TUSB_OS                 OPT_OS_PICO

#define CFG_TUD_ENABLED             1
#define CFG_TUD_MAX_SPEED           OPT_MODE_FULL_SPEED
#define CFG_TUSB_RHPORT0_MODE       (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)

#define CFG_TUD_ENDPOINT0_SIZE      64

#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN          __attribute__ ((aligned(4)))

// Three CDC: two UART bridges (ports A and B) and the control one.
// The RP2040 could manage more than three by endpoints (9 of 15 are used), but
// the third is not needed by the bridge itself - it is only for control and statistics.
#define CFG_TUD_CDC                 3
#define CFG_TUD_HID                 0
#define CFG_TUD_MSC                 0
#define CFG_TUD_MIDI                0
#define CFG_TUD_VENDOR              0

// TinyUSB's own FIFOs. The main buffering is in the bridge rings (main.c); these
// are only needed to survive the pause between host polls of the bulk endpoint.
#define CFG_TUD_CDC_RX_BUFSIZE      512
#define CFG_TUD_CDC_TX_BUFSIZE      512
#define CFG_TUD_CDC_EP_BUFSIZE      64

#endif  // TUSB_CONFIG_H_
