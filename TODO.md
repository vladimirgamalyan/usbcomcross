# TODO

## Status

The firmware and the `comcross` package are verified on a board with all four
jumpers: `comcross test` 10 of 10, `pytest` 16 of 16, and a one-hour
`comcross soak` (full duplex at line rate) without a single error; the numbers
are in the README. As a pair of COM ports for testing, the board is usable.

## Check on the board

Not covered by tests:

- **RTS/CTS at a megabaud.** The test runs at 115200. At 921600 with
  `flow both on`, compare the throughput with flow off: if it drops noticeably,
  raise the FIFO threshold in `port_set_flow()` from half to three quarters.
- **Tap timing on a live exchange.** The pause between request and reply
  should match what was ordered with `delay` or a rule.
- **Rules with an application that writes one byte at a time.** The board
  holds back the start of a frame that matches a pattern until it decides; it
  is worth looking at how that appears on the line with software that writes a
  frame byte by byte.

## Protocol-aware rules

Rules currently know nothing about the protocol: a frame is a pause in USB, a
pattern is bytes at the start. Once it is clear which software the tests are
for, these may come in handy:

- **Checksum recalculation.** In Modbus RTU, `corrupt` also breaks the CRC, so
  the frame is simply discarded. To test the reaction to a *valid* frame with
  wrong data, an action "change a byte and recalculate CRC16" is needed.
- **Pattern not only at the start.** `match` currently looks at the first bytes
  of a frame; for protocols with a preamble an offset or a search within the
  frame would be more convenient.
- **Fault on the line, not in USB.** Rules work before the transmit ring.
  Corruption "inside" a frame on the line, such as a stretched stop bit or a
  pause between the bytes of one frame, requires controlling the transmitter
  itself rather than the data.

## BOOTSEL by command

In testing, `bootsel` doesn't always work: sometimes Windows doesn't recognize
the ROM bootloader, and the only fix is to replug with BOOT held down. The
firmware disconnects from the bus and waits 300 ms before the switch; that
didn't help. Check whether it depends on the hub: plug the board directly into
a port on the computer.

## Unique serial number

The serial number is the flash chip's unique ID, but on some RP2040-Zero
batches (Puya P25Q16 flash, JEDEC ID `85 60 15`) that ID is shared by several
boards, so they get the same serial number. Make the serial unique even when
the flash ID isn't, e.g. generate a random ID once and store it in flash.

## Firmware diagnostics

When the board dropped off the bus in the middle of a `soak`, the only way to
tell "firmware hung", "USB dropped" and "cable pulled" apart was the LED. These
would help:

- uptime and the reason for the last reset in `info` (power, watchdog,
  reboot), so a test can see that the board has rebooted;
- a watchdog of a couple of seconds: hung firmware would restart by itself
  instead of leaving the setup dead until someone replugs it. The longest
  legitimate blocking operations now are `selftest` at about 0.4 s and UART
  reconfiguration to 300 baud at about 50 ms.

## Passing the host's DTR/RTS through to pins

`flow` is flow control between the board's ports: RTS is driven by the PL011
itself based on how full the receive FIFO is. The line state set by the
application doesn't reach the pins.

Passing it through is a separate task, and a harder one: setting the pins from
`tud_cdc_line_state_cb` is easy, but for the far end to see DSR/DCD/CTS the
board would have to send a `SERIAL_STATE` notification, and TinyUSB has no
public API for that, only writing to the notification endpoint by hand. Also,
the RTS/CTS pins are already taken by `flow`, so this would be either a mode
instead of it or more jumpers.

## Minor

- Ports A and B only drop off the bus together: it is a single USB device. The
  class of failures "one end dropped off, the other is alive" can't be
  reproduced on this board; that needs two separate devices.
- A second pair of ports would make the board dual-channel. There are no
  hardware UARTs left for that, but PIO can do UART, and on the RP2040 several
  more can be brought up.
- Tap timing for bytes held back by flow control is inaccurate: they sat in the
  FIFO while reception was stopped, and they get the time of the interrupt that
  came after.
- `main.c` has grown past two thousand lines. When the next big part comes
  along, it is worth splitting it up: bridge, rules, tap, control port.
