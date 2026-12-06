# Finding the ports and talking to the board from an application

Everything third-party code needs: how to recognize the board, how to get the
names of its three ports, and how to talk to the control port. From Python the
easiest way is the ready-made `comcross` package ([README](README.md#python-tests));
below is what it does internally, for those not writing in Python.

## Device identification

| What | Value |
|---|---|
| VID:PID | `1209:C0C5` |
| Interface `MI_00` | port A |
| Interface `MI_02` | port B |
| Interface `MI_04` | control |
| Serial number | the flash chip's unique ID, e.g. `E6614103E7452D2F` |

The serial number is the same for all three ports of one board and differs
between boards; that is how boards are told apart when there are several. COM
numbers stick to the board: they don't change when it is plugged into a
different USB socket.

> **Caveat:** some RP2040-Zero batches use a flash chip (Puya P25Q16, JEDEC ID
> `85 60 15`) whose "unique" ID is shared by several boards: several boards from
> one batch were seen reporting the same ID. Such boards get the same serial
> number and can't be told apart by it. If you use more than one board, check
> `info` on each of them.

## Finding the ports

### Python

```python
from comcross import find_board

ports = find_board()            # or find_board("E6614103E7452D2F") if there are several boards
ports.a, ports.b, ports.ctl     # 'COM33', 'COM31', 'COM32'
```

Without the package, using pyserial:

```python
from serial.tools import list_ports

ROLE = {0: "a", 2: "b", 4: "ctl"}   # interface number -> role

def find_ports() -> dict[str, str]:
    cands = [p for p in list_ports.comports() if (p.vid, p.pid) == (0x1209, 0xC0C5)]
    found, unplaced = {}, []
    for p in sorted(cands, key=lambda p: p.device):
        try:
            found[ROLE[int((p.location or "").rsplit(".", 1)[1])]] = p.device
        except (KeyError, IndexError, ValueError):
            unplaced.append(p.device)
    for role in ("a", "b", "ctl"):
        if role not in found and unplaced:
            found[role] = unplaced.pop(0)
    return found
```

The catch that keeps you from simply sorting the ports by COM number: on
Windows, `usbser` doesn't show the interface name, so all three ports are
called "USB Serial Device (COMxx)". The interface number is at the end of
`location` (`1-7.3:x.2`), but Windows gives no `location` at all to the
**first** interface of a composite device, so the port without one is port A.
Linux is simpler: the interface names (`COM cross port A`) come through, and
they are enough.

### Windows: PowerShell and .NET

```powershell
Get-CimInstance Win32_PnPEntity |
  Where-Object { $_.DeviceID -like 'USB\VID_1209&PID_C0C5&MI_*' } |
  ForEach-Object {
      [pscustomobject]@{
          Interface = [regex]::Match($_.DeviceID, 'MI_(\d\d)').Groups[1].Value
          Port      = [regex]::Match($_.Name, '\((COM\d+)\)').Groups[1].Value
      }
  } | Sort-Object Interface
```

```
Interface Port
--------- ----
00        COM14
02        COM15
04        COM16
```

Here the interface number is right there in `DeviceID`, no workarounds needed.
From .NET the same query goes through `System.Management`
(`ManagementObjectSearcher` over `Win32_PnPEntity`): `SerialPort.GetPortNames()`
returns neither VID nor PID and is no good for finding the board.

### Linux

```sh
ls /dev/serial/by-id/
```

Names look like `usb-usbcomcross_USB_COM_cross_<serial>-if00`, `-if02`,
`-if04`; the suffix is the interface number. The links are stable and tied to
the board's serial number. This was tested on Windows; on Linux the scheme is
the standard one for composite CDC devices.

## Working with ports A and B

- **DTR doesn't have to be set.** The board passes on received data regardless
  of it, which matters for .NET, where `SerialPort.DtrEnable` is `false` by
  default. If DTR does get set, the receive buffer is flushed at that moment,
  and the port starts with a clean slate, without data accumulated before it
  was opened.
- **Baud rate and format are applied to real hardware.** Both ends have to be
  configured the same way, otherwise there will be framing and parity errors,
  which is in fact one of the scenarios being tested.
- **The buffer is 4 KB in each direction.** If you write to the port faster
  than the configured baud rate allows, writes start to slow down: the board
  stops taking data from USB until the buffer drains. This is the same
  behavior as a real port, not an instant "written" with data loss.
- **The ports appear and disappear together**, since it is a single USB
  device. One end dropping off while the other stays alive can't be reproduced
  on this board.
- **Mark and space work**, but, as on a real UART, the format applies
  immediately: bytes that haven't gone out to the line yet will be sent with
  the new parity. Software using a 9-bit protocol over mark/space needs to wait
  for transmission to finish before switching, just as with any other port.
- **Flow control is between the board's ports, not with the host.**
  `flow both on` (plus the `GP3`-`GP6` and `GP7`-`GP2` jumpers) stops the
  transmitter when the receiving end isn't reading data. DTR and RTS set by the
  application don't reach the pins, and the board doesn't report CTS/DSR to the
  host.
- **Handshake on the application side doesn't block writes.** Tested: .NET
  `SerialPort` with `Handshake.RequestToSend` and `RequestToSendXOnXOff`,
  pyserial with `rtscts=True` read and write as without it; usbser doesn't wait
  for CTS on a CDC device. But `CtsHolding`, `DsrHolding` and `CDHolding`
  (`cts`, `dsr`, `cd` in pyserial) are always `false`: software that itself
  waits for these lines before communicating won't work with the board.
- **A frame for rules is delimited by a pause in USB, not on the line.** Two
  writes to the port less than `gap` (5 ms) apart count as one frame. If the
  protocol writes a frame in pieces with pauses in between, raise `gap` for
  that port.

## Control port

It opens like a regular COM port; baud rate and format don't matter to it.
Commands are text, terminated by `\r` or `\n`. The list of commands is in the
[README](README.md#control-port) and in `help`.

The port works in one of two modes:

- **text**, for humans: echo of input, tables, a `> ` prompt;
- **JSON**, for programs, enabled with `mode json`: no echo, no prompt, exactly
  one line per command.

Every time the port is opened (on the DTR rising edge) the board prints a
banner and goes back to text mode. A program opens the port, sends `mode json`
and skips everything that doesn't start with `{` until `{"ok":true}` arrives.

### JSON replies

Success without data is `{"ok":true}`. An error is `{"ok":false,"error":"..."}`
explaining what is wrong. Commands that return data add their own fields:

```json
{"ok":true,"version":"0.4","board":"E6614103E7452D2F"}
{"ok":true,"id":3}
{"ok":true,"stat":{"a":{"from_usb":0,"to_line":0,"from_line":0,"to_usb":0,"framing_err":0,"parity_err":0,"break_rcvd":0,"hw_overrun":0,"ovf_to_line":0,"ovf_to_usb":0,"flow_holds":0,"frames":0,"dropped":0,"corrupted":0,"in_flight":0},"b":{...}}}
{"ok":true,"cfg":{"seed":42,"a":{"baud":115200,"actual_baud":115207,"data_bits":8,"parity":"N","stop_bits":"1","dtr":false,"rts":false,"flow":false,"tap":false,"drop_ppm":0,"corrupt_ppm":0,"delay_ms":0,"jitter_ms":0,"gap_ms":5},"b":{...}}}
{"ok":true,"rules":[{"id":3,"port":"b","match":"0103..","skip":0,"times":1,"seen":1,"hits":1,"done":true,"action":"delay","ms":500}]}
{"ok":true,"selftest":{"a_to_b":true,"b_to_a":true,"rts_a_to_cts_b":true,"rts_b_to_cts_a":true}}
{"ok":true,"wires":{"faults":[{"kind":"short","pins":[0,1]}],"ok":false}}
```

| Command | Reply fields |
|---|---|
| `info` | `version`, `board` |
| `rule ...` | `id` of the new rule |
| `stat` | `stat.a`, `stat.b`: counters |
| `cfg` | `cfg.seed`, `cfg.a`, `cfg.b`: settings |
| `rules` | `rules`: an array; a rule's `times` of 0 means no limit, `match` of null means any frame; action parameters: `ms` for delay, `offset` and `count` for drop (0 means to the end), `offset` and `xor` for corrupt, `keep` for cut |
| `selftest` | `selftest`: four flags |
| `wires` | `wires.ok`, `wires.faults`: `kind` is `open`, `flaky`, `short`, `gnd`, `vcc` or `untestable`; `pins` are GP numbers |

`help` doesn't work in JSON mode; it is help for humans.

### Tap lines

While `tap` is on, traffic lines arrive between replies. In JSON mode they are
marked by the `tap` field:

```json
{"tap":"a>b","t":12.345678,"hex":"010300100002C5CE"}
{"tap":"b>a","t":12.361204,"hex":"7F00","flags":"F."}
{"tap":"a>b","skipped":120}
```

`t` is seconds since the board started, at the end of the line's first byte.
`flags` is present only if the line had line errors, one character per byte:
`.` no error, `F` framing error, `P` parity error, `B` BREAK, `O` receiver FIFO
overrun. `skipped` is how many bytes were not shown because the reader couldn't
keep up.

### Example without the library

```python
import json, serial

ctl = serial.Serial(ctl_port, 115200, timeout=2)

def command(line: str) -> dict:
    ctl.write((line + "\r").encode())
    while True:
        raw = ctl.readline().strip()
        if not raw.startswith(b"{"):
            continue                    # banner, echo before mode json
        reply = json.loads(raw)
        if "tap" in reply:
            continue                    # traffic lines, if tap is on
        if not reply["ok"]:
            raise RuntimeError(reply["error"])
        return reply

command("mode json")
command("defaults")
command("rule b match 0103 delay 1500")   # the reply to a 01 03 request will be 1.5 s late
...
print(command("stat")["stat"]["b"]["framing_err"])
```

The control port is only needed for faults, statistics and tap: if a test only
needs a plain pair of ports, there is no need to open it at all. It can't be
held open by more than one program at a time, like any COM port.
