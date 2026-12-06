# usbcomcross

Two COM ports on one board, a [Waveshare RP2040-Zero](https://www.waveshare.com/rp2040-zero.htm)
(about $4–6 from Waveshare or LCSC), connected by a real UART. Plug in a single cable
and a pair of ports appears on the host: whatever is written to one is read
from the other, and vice versa.

It is meant for testing software that talks to a serial port. A pair of
virtual ports (`com0com`, `socat`) does the same job, installs in five minutes
and costs nothing, but it has no transmission speed: a block arrives instantly
and in one piece. Anything that depends on timing, such as Modbus RTU
inter-character gaps or reply timeouts, cannot be tested on a virtual pair at
all. Here bytes travel over a real line at the real baud rate, and that same
line produces framing errors, parity errors and BREAK.

On top of that the board does what no off-the-shelf USB-UART adapter can: it
drops, corrupts and delays bytes on command, either at random or in a specific
frame, and shows what goes over the line. From Python it is driven by the
`comcross` package, which includes a pytest fixture.

## Hardware

![Jumpers on the RP2040-Zero: GP0-GP5 and GP4-GP1 for the UART, GP3-GP6 and GP7-GP2 for RTS/CTS](docs/wiring.svg)

The board is a **Waveshare RP2040-Zero**. Two jumpers go on the right-hand
header, where pins GP0 through GP8 run in a row; use female-to-female wires or
solder them in (they are soldered on the test setup):

| From | To | What it is |
|---|---|---|
| `GP0` | `GP5` | port A TX to port B RX |
| `GP4` | `GP1` | port B TX to port A RX |

No ground wire is needed: it is a single board, so both ports share ground by
definition. Nothing else needs to be soldered or connected.

For hardware flow control (RTS/CTS), add two more jumpers on the same header:

| From | To | What it is |
|---|---|---|
| `GP3` | `GP6` | port A RTS to port B CTS |
| `GP7` | `GP2` | port B RTS to port A CTS |

They are only needed if your tests need flow control; without them the board
works as before. Flow control is enabled with the `flow` command and is off by
default, and the RTS and CTS pins are inputs with pull-downs. `selftest` shows
whether these jumpers are present.

After soldering, run `wires`. `selftest` sees that a signal gets through, but
not that it also gets somewhere it shouldn't: a blob of solder between
neighboring pins goes unnoticed. `wires` takes all nine pins away from the
UARTs for a tenth of a second, drives a one and a zero onto each pin in turn,
and watches which other pins follow:

```
GP0 - GP5  ok
GP1 - GP4  ok
GP2 - GP7  ok
GP3 - GP6  ok
GP8        free, ok
result: ok
```

Problems are reported on separate lines: `OPEN`, `SHORT`, `FLAKY CONTACT`,
`SHORTED TO GND` or `SHORTED TO 3V3`.

A case for the board is in `case/`: bottom (`rp2040_zero_bottom.stl`,
22 × 27.35 × 13.5 mm) and top (`rp2040_zero_top.stl`, 22 × 27.35 × 10.5 mm).

The pins are 3.3 V logic. If you wire GP0/GP1 to an external device instead of
the jumpers, note that this is neither RS-232 nor RS-485: do not connect it to
such interfaces without a level shifter.

## What appears on the host

Three serial ports with the same VID:PID `1209:C0C5`. `1209` is the
[pid.codes](https://pid.codes) VID for open-source hardware; PID `C0C5` is not
allocated yet, registration with pid.codes is pending.

The ports have to be told apart by interface number: on Windows, `usbser` does
not show the interface name from the descriptor, so all three are called the
same, "USB Serial Device (COMxx)":

| Interface | What it is |
|---|---|
| `MI_00` | port A, bridged to UART0 |
| `MI_02` | port B, bridged to UART1 |
| `MI_04` | control, statistics, fault injection |

`uv run comcross list` does this for you: pyserial puts the interface number at
the end of `location` (`1-7.3:x.2`), but Windows gives no `location` at all to
the first interface of a composite device, so the port without one is port A.
Linux is simpler: the interface names, `COM cross port A` and the others, come
through. Multiple boards are told apart by serial number, which is the same for
all three ports of one board.

The serial number is taken from the flash chip's unique ID, so Windows keeps the
same COM numbers for a board and does not hand out new ones when it is plugged
into a different USB socket.

> **Caveat:** some RP2040-Zero batches use a flash chip (Puya P25Q16, JEDEC ID
> `85 60 15`) whose "unique" ID is shared by several boards: several boards from
> one batch were seen reporting the same ID. Such boards get the same serial
> number and can't be told apart by it. If you use more than one board, check
> `info` on each of them.

How to find these ports from your own code is described in
[`INTEGRATION.md`](INTEGRATION.md): ready-made snippets for Python, PowerShell,
.NET and Linux, the control port protocol, and what to keep in mind when
working with ports A and B.

## Building

Prerequisites:

- [pico-sdk](https://github.com/raspberrypi/pico-sdk) (the firmware is built
  with 2.3) with its submodules, since TinyUSB comes from there;
- Arm GNU Toolchain (`arm-none-eabi`);
- CMake;
- Ninja.

Point `PICO_SDK_PATH` at the SDK, make sure `cmake`, `ninja` and
`arm-none-eabi-gcc` are on `PATH`, then build:

```sh
export PICO_SDK_PATH=/path/to/pico-sdk

cmake -S firmware -B firmware/build -G Ninja
cmake --build firmware/build
```

The result is `firmware/build/usbcomcross.uf2`.

## Flashing

```powershell
pwsh tools/flash.ps1
```

The script waits for the board to show up as the `RPI-RP2` volume, copies the
`.uf2` onto it and checks the result: the volume must go away (the board has
left BOOTSEL) and the board must come back as `1209:C0C5`. If the board stays
in BOOTSEL, which happens when the copy starts before the volume is ready, the
script copies again, up to three times. It exits with an error instead of
reporting success when the board never leaves BOOTSEL or doesn't come back up.
For another firmware pass `-Uf2 <file>` and `-DeviceId ''`. The board enters BOOTSEL when you hold BOOT for more than
three seconds, when you send `bootsel` to the control port, or when you hold
BOOT while plugging in the cable. The board can't be bricked: the bootloader is
in ROM.

The `bootsel` command doesn't always work: sometimes the ROM bootloader isn't
recognized and Windows shows "Unknown USB Device (Device Descriptor Request
Failed)". The only fix is to replug with BOOT held down. In testing this
happened in two attempts out of three, while entering BOOTSEL from the stock
pico-sdk firmware (by opening its port at 1200 baud) worked on the first try.

## Control port

Open it with any terminal at any baud rate; the port doesn't care.

| Command | What it does |
|---|---|
| `help` | list commands |
| `info` | firmware version and serial number |
| `stat` | counters for both ports: bytes, frames, line errors, overflows |
| `cfg` | what the host has set on the ports, fault injection, seed |
| `clear` | reset the counters |
| `defaults` | turn off all fault injection, rules, flow and tap |
| `selftest` | send bytes over the line and check that the jumpers are in place |
| `wires` | wiring check of GP0–GP8: open circuits, shorts between pins and to the rails |
| `drop a\|b\|both <ppm>` | drop bytes on their way to the line (`1000000` drops all) |
| `corrupt a\|b\|both <ppm>` | flip a random bit in a byte |
| `delay a\|b\|both <ms>` | hold written data before the line, up to 60 s |
| `jitter a\|b\|both <ms>` | plus a random extra delay from zero up to this much |
| `seed <n>` | reseed the generators: the same random faults on the same bytes |
| `rule a\|b [match <hex>] [skip <n>] [times <n>\|always] <action>` | fault in a specific frame, see below |
| `rules`, `rules clear`, `rule del <id>` | list rules, delete all, delete one |
| `gap a\|b\|both <ms>` | USB pause that separates frames, 5 ms by default |
| `break a\|b <ms>` | assert BREAK for the given time |
| `flow a\|b\|both on\|off` | RTS/CTS hardware flow control |
| `tap a\|b\|both on\|off` | show on the control port what a port sent to the line |
| `mode json\|text` | one-line JSON replies, for programs |
| `led on\|off` | LED |
| `bootsel` | enter BOOTSEL for reflashing |
| `reset` | reboot the board |

Fault injection is applied on the path **from USB to the line**: what gets
corrupted and delayed is what was written to this port, and the other end is
the one that sees it.

### Delay and jitter

`delay` and `jitter` are for testing timeouts: a reply that arrives later than
expected. What gets delayed is not each byte but a batch: whatever the board
took from USB in one read, usually a single write by the application. The delay
counts from the moment the board took it: `delay b 500` means a reply written
to B goes out on the line no earlier than 500 ms later. With `jitter`, each
batch also gets a random extra delay from zero up to the given value, but
batches never overtake one another.

Delayed data sits in the same 4 KB ring: if more is written to the port during
the delay, writes to it slow down, as with a slow line.

### Fault in a specific frame

Random faults are good for shaking out software, but a test that fails on them
can't be reproduced. Rules hit precisely: "drop bytes 2 and 3 of the second
frame", "delay a reply starting with `01 03` by 800 ms".

A **frame** is a run of bytes from USB with no pause longer than `gap` (5 ms by
default) between them. Usually that is one write by the application: a request,
a reply, a packet. It doesn't depend on the protocol; the board knows nothing
about Modbus or anything else.

```
rule b match 0103 delay 800            a reply starting with 01 03 comes 800 ms late
rule a skip 1 drop 1 2                 in the second frame from A, drop bytes 1 and 2
rule a match 01..10 always corrupt 3 0x80   in every frame 01 ?? 10 ..., flip the top bit of the 4th byte
rule b times 3 drop                    the next three frames from B vanish entirely
rule a cut 5                           the next frame is cut off after 5 bytes
```

- `match` is the start of the frame in hex, `..` is any byte, up to 16 bytes.
  Without `match` any frame matches.
- `skip n` skips n matching frames. `times n` applies the rule n times (1 by
  default), `always` without limit.
- Actions: `delay <ms>` delays the whole frame; `drop` drops the whole frame,
  `drop <from>` from that byte to the end, `drop <from> <count>`;
  `corrupt <byte> [<xor>]` XORs with a mask, `0x01` by default; `cut <n>` keeps
  n bytes.
- Bytes are counted from zero. Up to 8 rules per port; if several match a
  frame, the first one in order is applied, but every rule's `skip` counts it.

A rule that has finished stays in `rules`, with its "seen" and "applied"
counters, until it is deleted, so a test can check that the fault really
happened.

While the start of a frame matches the start of some pattern, the board holds
it back: it can only decide whether the frame matches after seeing enough
bytes. Usually the whole frame arrives in one USB packet and there is no delay;
if the application writes one byte at a time, the first bytes wait for the
rest. Traffic that doesn't look like any pattern goes through without delay.

### Reproducibility

`seed 42` reseeds the generators: with the same traffic, `drop`, `corrupt` and
`jitter` fire on the same bytes. Each port has its own generators, so traffic
on one doesn't shift faults on the other. Without `seed`, faults differ from
run to run.

### Flow control

`flow both on` enables RTS/CTS on both ports, and from then on the board
behaves like a pair of real ports with hardware flow control. If the
application on the receiving end doesn't read the data, the board's ring fills
up, reception is held, the PL011 deasserts RTS, the transmitter on the other
end stops on CTS, and writes to the sending port stall instead of losing bytes.
How many times reception was held is shown in `stat`, line `flow holds`.

It must be enabled on both ends: one port's CTS listens to the other's RTS.
This is flow control between the board's ports, not a passthrough of the host's
lines: DTR and RTS set by the application are still only visible in `cfg`.

### Traffic tap

`tap a on` prints to the control port everything port A sent to the line, as
port B received it:

```
   12.345678  0.000000 A>B 01 03 00 10 00 02 C5 CE
   12.361204 +0.007856 B>A 01 03 04 00 2A 00 00 7B F3
   12.371012 +0.009330 A>B 00(B)
```

The time is seconds since the board started, followed by the pause since the
previous line. A line ends after 16 bytes, at a pause longer than two
characters, and where the opposite direction cuts in. Flags after a byte: `(F)`
framing error, `(P)` parity error, `(B)` BREAK, `(O)` receiver FIFO overrun.

The time of each byte is reconstructed to within a fraction of a character:
the PL011 doesn't report when a byte was received, only when the interrupt
arrived. If the terminal can't keep up with the line (at 921600 baud that is
unavoidable), the excess is skipped and a separate line reports how many bytes
were not shown.

The easiest way to watch is the utility, which turns tap on and off itself:

```sh
uv run comcross tap both
```

## Python tests

The `comcross` package lives in this same repository (`host/comcross`). Add it
to the project with your tests by path:

```sh
uv add --dev --editable /path/to/usbcomcross
```

After that pytest gets two fixtures. `comcross` is the board, with faults,
rules, flow and tap turned off and counters reset before and after each test:

```python
def test_client_retries_after_lost_reply(comcross):
    comcross.drop_frame("b", match=b"\x01\x03")         # the first reply is lost
    with comcross.serial("a", 9600) as master, comcross.serial("b", 9600) as device:
        client = MyModbusClient(master, timeout=0.5)
        start_fake_device(device)
        assert client.read_holding(0x10, 2) == [42, 0]   # the client asked again
    assert comcross.rules()[0].hits == 1

def test_timeout_is_reported(comcross):
    with comcross.delay_frame("b", 2000, times=None):    # every reply 2 s late
        ...
```

`comcross_board` is the same connection for the whole session, without the
reset. Without a board, tests using these fixtures are skipped; on a test setup
where the board must be present, use `pytest --comcross-required`. With several
boards, use `--comcross-serial` or the `COMCROSS_SERIAL` environment variable.

Without pytest:

```python
from comcross import Board

with Board.open() as board:
    board.defaults()
    rule = board.corrupt_byte("a", 3, xor=0x80, match="01..10", times=None)
    with board.tap("both") as tap:
        ...
    print(board.stat().b.parity_err, rule.hits, tap.data("a>b").hex())
```

What `Board` offers: `stat()`, `cfg()`, `info()`, `clear()`, `defaults()`,
`selftest()`, `wires()`; `drop`, `corrupt`, `delay`, `jitter`, `seed`, `gap`,
`flow`, `send_break`; the rules `delay_frame`, `drop_frame`, `corrupt_byte`,
`cut_frame` (each returns a `Rule` object, which is also a context manager that
deletes the rule); `rules()`, `clear_rules()`; `tap()`; `serial("a", ...)` opens
a board port; `command("...")` sends any control port command and returns the
parsed JSON reply. If the board refuses a command, a `CommandError` exception is
raised with the board's explanation.

## Checking from the host

```sh
uv run comcross list      # which COM numbers the ports got
uv run comcross test      # acceptance test: integrity, timing, framing errors, fault injection
uv run comcross ctl stat  # a command to the control port, reply as text
uv run comcross tap       # line traffic, until Ctrl+C
uv run pytest             # rules, seed, tap through the library
uv run comcross soak      # an hour of full duplex at line rate, checking every packet
```

`soak` is for trusting the board over the long run. Both ports stream packets
with a sequence number and CRC32 to each other at full line rate, in phases at
9600, 115200 and 921600 baud (time split 1:2:3). The host catches every loss,
corruption and reordering, and at the end of each phase checks the whole chain
against the board's counters: sent by the host, received by the port from USB,
sent to the line, received by the other port, passed to the host, received by
the host, byte for byte. Every 10 seconds the board's line error and overflow
counters must still be zero. `--minutes`, `--bauds` and `--seed` change the
duration, the baud rates and the data.

A 60-minute run: 180.2 MB in each direction, 1,616,144 and 1,615,240 packets,
not one lost, corrupted or out of order; writes never stalled, the board's
error counters stayed at zero for all 60 minutes, and the check against the
board matched in all three phases. Throughput was at the line limit in every
phase: 581 KB in 10 minutes at 9600, 13.8 MB in 20 at 115200, 165.7 MB in 30 at
921600.

That the test does not miss errors was checked the other way round: with
`drop a 500` (0.05 %) it counted 369 lost packets in A>B and a mismatch of "384
bytes fewer to the line than from USB"; with `corrupt b 500`, 360 corrupted
packets in B>A with matching counters. The opposite direction was clean both
times.

`test` is what the board was made for: it checks not only that the bytes
arrived, but that a block at 9600 baud took the quarter of a second it should
have, rather than arriving instantly. Beyond that it checks mark and space,
delay and jitter, tap and, if `selftest` found the RTS/CTS jumpers, flow
control. `pytest` in the repository root exercises rules and seed through the
library; the tests double as usage examples (`tests/test_rules.py`).

Results on a board with all four jumpers. `pytest`: 16 of 16, four runs in a
row: rules (drop, cut, corrupt by pattern, delay of matching frames only),
seed, tap, rejection of malformed commands. `comcross test`:

| Check | Result |
|---|---|
| wiring check | all four pairs in place, no shorts or open circuits, GP8 free |
| integrity | 9600 / 115200 / 921600 baud, up to 16 KB, both directions, not a single mismatch |
| timing | 267 ms against the expected 267 ms at both tested baud rates |
| framing errors | 42 per 64 bytes with mismatched format |
| parity errors | 32 per 64 bytes |
| mark and space | paired with even, an error on exactly 32 of 64 bytes: mark on `0x00`, space on `0x01` |
| BREAK | received as BREAK at the far end |
| injected loss | at 50 %, 131 of 256 bytes arrived |
| delay | 301 ms with `delay a 300`; USB without injection up to 1 ms |
| jitter | 6 to 185 ms with `jitter a 200` |
| tap | an 8-byte frame at 9600 shown as one `a>b` line |
| RTS/CTS | port B closed: A stalled after sending 4673 of 32,000 bytes to the line; B open: all 32,000 arrived, 0 lost |

### Why line errors are tested with format, not baud rate

The obvious way to get a framing error, mismatching the baud rates, does not
work, and it is worth knowing in advance:

- at an even ratio (say 2:1) there are no errors at all: the receiver catches
  the start of the first character, and its stop bit lands exactly on the stop
  bit of the second one, so the character "fits" every time while the data is
  completely garbled;
- at a large ratio, on zeros the receiver sees the line held low for longer
  than a character, which by definition is a BREAK, and that is exactly what
  the PL011 reports.

So the format is mismatched instead: the receiver reads as 8E1 what was sent as
8N1. The extra parity bit shifts the receiver's stop bit exactly onto the start
of the next character. For `0x7F` the parity happens to match, giving a clean
framing error; for `0xFF` it doesn't, giving a clean parity error.

## LED

| Color | Meaning |
|---|---|
| white flash | firmware started |
| yellow | the host has not configured the device yet |
| green | on the bus, no traffic |
| cyan | traffic |
| red | line error or buffer overflow |
| three green flashes | self-test from the BOOT button passed |
| three red flashes | self-test failed: check the jumpers |

A short press of BOOT runs the same self-test as the `selftest` command, a way
to check the jumpers with no host at all.

## Internals

The firmware is `firmware/main.c`, built on pico-sdk 2.3 and TinyUSB. Each port
is a pair of 4 KB rings: from USB to the line and from the line to USB.

Reception from the line is interrupt-driven: the PL011 FIFO is only 32 bytes,
which at a megabaud is 320 µs, and the main loop can easily spend that long
inside `tud_task()`. Transmission is done from the main loop, as much as fits
in the FIFO.

Exactly as much is read from CDC as fits in the ring. While bytes sit in the
TinyUSB FIFO, the host is throttled by itself, so an application writing to the
port faster than the configured baud rate allows behaves exactly as on a real
port, instead of getting an instant "written" and losing data.

`SET_LINE_CODING` from the host is applied to the hardware: baud rate, data
bits, stop bits and parity, including mark and space. Those are not in the SDK
API, so the format is written directly to `UARTLCR_H`: the `SPS` bit (stick
parity) together with `PEN` makes the parity bit constant. A repeated
`SET_LINE_CODING` with the same format (Windows sends one on every
`SetCommState`) is skipped, because reconfiguring briefly disables the UART.

The delay doesn't keep a timestamp per byte but a queue of 256 marks for
batches: where in the ring a batch starts and when it may be released.
Transmission takes everything from the ring up to the first batch whose delay
has not expired yet.

With flow enabled, a full ring does not overflow: the interrupt handler stops
taking bytes and masks the receive interrupts, the FIFO fills up, and the PL011
itself deasserts RTS. The main loop releases reception once a quarter of the
ring is free. During that time the FIFO threshold is raised to half: at the
minimum of 4 bytes, RTS would be deasserted in the window between the interrupt
arriving and being handled.

Tap captures bytes in the receive interrupt handler into a separate buffer of
1024 entries with timestamps and error flags, and the main loop prints them:
one line per pass, and only when the control port FIFO has room for it, so the
bridge never waits for the terminal.

Rules sit on the path from USB to the ring. Every byte goes through frame
parsing: a USB pause longer than `gap` closes the frame (data waiting in the
TinyUSB FIFO while the ring is full does not count as a pause). While at least
one live rule with a pattern can still match, the start of the frame
accumulates in a 16-byte buffer; as soon as it is clear which rule applies (or
none), the buffer goes into the ring and the rest of the frame passes straight
through. A rule's delay is the same mark in the queue as for `delay`, only
placed before the first byte of the frame and counted from its arrival.

## Not done yet

Protocol-aware rules (CRC recalculation, faults inside a frame on the
line, such as a stretched stop bit), passing the host's DTR/RTS through to pins, dropping just one of the
ports, extra ports on PIO: see [`TODO.md`](TODO.md).

## License

MIT, see [`LICENSE`](LICENSE). The case STL files in `case/` are the author's
own design and are under the same license.

`firmware/ws2812.pio` is derived from
[pico-examples](https://github.com/raspberrypi/pico-examples) and
`firmware/pico_sdk_import.cmake` comes from
[pico-sdk](https://github.com/raspberrypi/pico-sdk); both are © Raspberry Pi
(Trading) Ltd, BSD-3-Clause.
