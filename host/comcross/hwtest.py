"""Board acceptance test: `comcross test`.

Checks the hardware and firmware themselves (integrity, real timing, line
errors, BREAK, fault injection, tap, RTS/CTS) and prints the measurements, so
you see not just "ok" but by how much. Rules and seed are covered by the pytest
tests in tests/.
"""

import threading
import time

import serial

from .board import Board


def _xfer(src: serial.Serial, dst: serial.Serial, payload: bytes, timeout: float = 5.0) -> bytes:
    src.write(payload)
    src.flush()

    got, deadline = b"", time.monotonic() + timeout
    while len(got) < len(payload) and time.monotonic() < deadline:
        if chunk := dst.read(len(payload) - len(got)):
            got += chunk
    return got


def _pair(board: Board, baud: int, **kw) -> tuple[serial.Serial, serial.Serial]:
    a = board.serial("a", baud, timeout=2, **kw)
    b = board.serial("b", baud, timeout=2, **kw)
    a.reset_input_buffer()
    b.reset_input_buffer()
    return a, b


def check_integrity(board: Board) -> bool:
    print("\n--- integrity in both directions ---")
    ok = True
    for baud, size in ((9600, 128), (115200, 4096), (921600, 16384)):
        payload = bytes((i * 37 + 11) & 0xFF for i in range(size))
        a, b = _pair(board, baud)
        with a, b:
            for src, dst, label in ((a, b, "A -> B"), (b, a, "B -> A")):
                got = _xfer(src, dst, payload)
                good = got == payload
                ok &= good
                matched = sum(x == y for x, y in zip(got, payload, strict=False))
                print(f"{baud:>7} baud  {size:>6} bytes  {label}  "
                      f"{'ok' if good else f'FAIL: received {len(got)}, matched {matched}'}")
    return ok


def check_timing(board: Board) -> bool:
    """The check that matters most for the whole idea: the transfer rate must be real.

    A virtual port pair delivers a block instantly; baud rate does not exist there.
    Here a block must take exactly as long as it occupies on the line.
    """
    print("\n--- is the timing real ---")
    ok = True
    for baud, size in ((9600, 256), (38400, 1024)):
        payload = bytes(size)
        expected = size * 10 / baud          # 8 data bits + start + stop
        a, b = _pair(board, baud)
        with a, b:
            t0 = time.perf_counter()
            got = _xfer(a, b, payload, timeout=10)
            elapsed = time.perf_counter() - t0

        good = len(got) == size and expected * 0.8 <= elapsed <= expected * 1.5
        ok &= good
        print(f"{baud:>7} baud  {size:>6} bytes  expected {expected * 1000:7.0f} ms  "
              f"got {elapsed * 1000:7.0f} ms  {'ok' if good else 'FAIL'}")
    return ok


def _mismatch(board: Board, payload: bytes, parity_a: str, parity_b: str) -> tuple[int, int, int]:
    """Send from A in one format what B reads in another. Returns (framing, parity, break) on B.

    It is the format that has to mismatch, not the baud rate: a receiver fed zeros
    at ten times its rate sees the line low for longer than a character, which is
    a BREAK, and never gets to a framing error. An extra parity bit shifts the
    receiver's stop bit exactly onto the start of the next character.
    """
    board.clear()
    a = board.serial("a", 9600, parity=parity_a)
    b = board.serial("b", 9600, parity=parity_b)
    with a, b:
        a.write(payload)
        a.flush()
        time.sleep(0.3)
        b.read(256)

    s = board.stat().b
    return s.framing_err, s.parity_err, s.break_rcvd


def check_framing(board: Board) -> bool:
    """A pure framing error: for 0x7F the parity matches but the stop bit does not."""
    print("\n--- framing errors ---")
    framing, parity, brk = _mismatch(board, b"\x7f" * 64, serial.PARITY_NONE, serial.PARITY_EVEN)
    ok = framing > 0
    print(f"A sends 8N1, B reads 8E1, 64 bytes of 0x7F: framing {framing}, parity {parity}, "
          f"break {brk}  {'ok' if ok else 'FAIL (receiver does not see line errors)'}")
    return ok


def check_parity(board: Board) -> bool:
    """For 0xFF the parity does not match either; the receiver must catch exactly that."""
    print("\n--- parity errors ---")
    framing, parity, brk = _mismatch(board, b"\xff" * 64, serial.PARITY_NONE, serial.PARITY_EVEN)
    ok = parity > 0
    print(f"A sends 8N1, B reads 8E1, 64 bytes of 0xFF: framing {framing}, parity {parity}, "
          f"break {brk}  {'ok' if ok else 'FAIL'}")
    return ok


def check_mark_space(board: Board) -> bool:
    """Mark and space: the parity bit is constant, one and zero respectively.

    The receiver reads in even parity: it expects a parity bit equal to the number
    of ones in the byte modulo two. 0x00 needs a zero, 0x01 needs a one, so mark
    must give an error on exactly the 0x00 bytes and space on exactly the 0x01 bytes.
    """
    print("\n--- mark and space ---")
    payload = b"\x00" * 32 + b"\x01" * 32
    ok = True
    for label, pa, pb, want in (
        ("8M1 -> 8M1", serial.PARITY_MARK,  serial.PARITY_MARK,  0),
        ("8S1 -> 8S1", serial.PARITY_SPACE, serial.PARITY_SPACE, 0),
        ("8M1 -> 8E1", serial.PARITY_MARK,  serial.PARITY_EVEN,  32),   # error on 0x00
        ("8S1 -> 8E1", serial.PARITY_SPACE, serial.PARITY_EVEN,  32),   # error on 0x01
    ):
        framing, parity, _ = _mismatch(board, payload, pa, pb)
        good = parity == want and framing == 0
        ok &= good
        print(f"{label}, 32 x 0x00 + 32 x 0x01: parity {parity} (expected {want}), framing {framing}  "
              f"{'ok' if good else 'FAIL'}")
    return ok


def check_break(board: Board) -> bool:
    """A BREAK asserted at one end must arrive at the other as a BREAK."""
    print("\n--- BREAK ---")
    board.clear()
    a = board.serial("a", 9600)
    b = board.serial("b", 9600)
    with a, b:
        board.send_break("a", 20)
        time.sleep(0.2)
        b.read(64)

    got = board.stat().b.break_rcvd
    print(f"break a 20 ms: received on B {got}  {'ok' if got else 'FAIL'}")
    return got > 0


def check_inject(board: Board) -> bool:
    """Half the bytes must be lost on command, which no ordinary adapter can do."""
    print("\n--- loss injection ---")
    board.drop("a", 500000)
    try:
        a, b = _pair(board, 115200)
        with a, b:
            got = _xfer(a, b, bytes(range(256)), timeout=2)
    finally:
        board.drop("a", 0)

    ok = 64 <= len(got) <= 192      # 50 % with a margin for variance
    print(f"drop a 50%: {len(got)} of 256 bytes arrived  {'ok' if ok else 'FAIL'}")
    return ok


def check_delay(board: Board) -> bool:
    """Delay and jitter: a byte must not arrive earlier than requested.

    The delay is measured from the write to A to the read from B, so the USB
    latency itself adds to it; it is measured separately, without injection.
    """
    print("\n--- delay and jitter ---")
    a, b = _pair(board, 115200)
    with a, b:
        def latency() -> float:
            b.reset_input_buffer()
            t0 = time.perf_counter()
            a.write(b"\x55")
            got = b.read(1)
            return time.perf_counter() - t0 if got else float("inf")

        base = max(latency() for _ in range(5))

        board.delay("a", 300)
        try:
            delayed = [latency() for _ in range(3)]
        finally:
            board.delay("a", 0)

        board.jitter("a", 200)
        try:
            jittered = [latency() for _ in range(12)]
        finally:
            board.jitter("a", 0)

    ok_delay = all(0.3 <= d <= 0.3 + base + 0.05 for d in delayed)
    print(f"no injection: up to {base * 1000:.0f} ms over USB")
    print(f"delay a 300: {', '.join(f'{d * 1000:.0f}' for d in delayed)} ms  "
          f"{'ok' if ok_delay else 'FAIL'}")

    # 12 uniform values on 0..200 ms fall within a spread under 80 ms
    # with a probability of about 0.03 %.
    spread = max(jittered) - min(jittered)
    ok_jitter = all(d <= 0.2 + base + 0.05 for d in jittered) and spread >= 0.08
    print(f"jitter a 200: from {min(jittered) * 1000:.0f} to {max(jittered) * 1000:.0f} ms, "
          f"spread {spread * 1000:.0f} ms  {'ok' if ok_jitter else 'FAIL'}")
    return ok_delay and ok_jitter


def check_tap(board: Board) -> bool:
    """A frame from A must show up in tap as a single a>b line."""
    print("\n--- tap ---")
    frame = bytes([0x01, 0x03, 0x00, 0x10, 0x00, 0x02, 0xC5, 0xCE])

    with board.tap("a") as tap:
        a, b = _pair(board, 9600)
        with a, b:
            _xfer(a, b, frame)
        tap.wait(lambda t: t.data("a>b") == frame)

    lines = [f for f in tap.frames if f.direction == "a>b"]
    ok = any(f.data == frame and not f.has_errors for f in lines)
    for f in lines:
        print(f"{f.t:12.6f} {f.direction} {f.data.hex(' ').upper()}")
    print(f"expected a single a>b line {frame.hex(' ').upper()}  {'ok' if ok else 'FAIL'}")
    return ok


def check_flow(board: Board, jumpers: bool) -> bool | None:
    """The receiver does not read: the transmitter must stall, not lose bytes.

    Port B stays closed the whole time: the host does not drain it, the board's
    ring fills up, the PL011 deasserts RTS, and port A stops transmitting via CTS.
    Losses are checked with the board's counters, not by what is read from B:
    pyserial flushes the driver buffer when opening the port, so whatever the
    driver had already pulled from the board would be lost on the host, not on
    the line.
    """
    print("\n--- hardware flow control ---")
    if not jumpers:
        print("no GP3-GP6 and GP7-GP2 jumpers, skipping")
        return None

    size = 32000                            # 2.8 s at 115200
    payload = bytes((i * 37 + 11) & 0xFF for i in range(size))

    # The format set by the host survives closing the port. B stays closed, so
    # its baud rate is set in advance: otherwise it would receive 115200 at
    # whatever the previous check left behind.
    board.serial("b", 115200).close()

    board.flow("both", True)
    board.clear()
    try:
        with board.serial("a", 115200, write_timeout=20) as a:
            writer = threading.Thread(target=a.write, args=(payload,), daemon=True)
            writer.start()
            time.sleep(3.5)
            stalled = board.stat()

            b = serial.Serial()
            b.port, b.baudrate, b.timeout = board.ports.b, 115200, 0.5
            b.dtr = False                   # a DTR edge would flush what the board has buffered
            b.open()
            with b:
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    b.read(8192)
                    if not writer.is_alive() and board.stat().b.from_line >= size:
                        break
            writer.join(timeout=1)
        done = board.stat()
    finally:
        board.flow("both", False)

    held_at, holds = stalled.a.to_line, stalled.b.flow_holds
    arrived = done.b.from_line
    lost = done.b.ovf_to_usb + done.b.hw_overrun + done.b.framing_err

    ok_stall = held_at < size // 2 and holds > 0
    ok_whole = arrived == size and lost == 0
    print(f"B closed for 3.5 s: A sent {held_at} of {size} to the line, B reception held off "
          f"{holds} times  {'ok' if ok_stall else 'FAIL (transmitter did not stall)'}")
    print(f"B open: {arrived} of {size} arrived at B, lost on the board {lost}  "
          f"{'ok' if ok_whole else 'FAIL'}")
    return ok_stall and ok_whole


def run(board: Board) -> int:
    info = board.info()
    print(f"usbcomcross {info['version']}, board {info['board']}")
    print(f"port A {board.ports.a}, port B {board.ports.b}, control {board.ports.ctl}")
    board.defaults()

    print("\n--- jumpers ---")
    wires = board.wires()
    for fault in wires["faults"]:
        print(f"wiring check: {fault['kind']} on GP{' and GP'.join(map(str, fault['pins']))}")
    selftest = board.selftest()
    print(f"wiring check GP0-GP8 {'ok' if wires['ok'] else 'FAIL'}, "
          f"data A->B {'ok' if selftest['a_to_b'] else 'NO'}, B->A {'ok' if selftest['b_to_a'] else 'NO'}, "
          f"RTS/CTS {'present' if selftest['rts_a_to_cts_b'] and selftest['rts_b_to_cts_a'] else 'absent'}")
    jumpers = selftest["rts_a_to_cts_b"] and selftest["rts_b_to_cts_a"]

    results = {
        "integrity":      check_integrity(board),
        "timing":         check_timing(board),
        "framing errors": check_framing(board),
        "parity":         check_parity(board),
        "mark/space":     check_mark_space(board),
        "BREAK":          check_break(board),
        "injection":      check_inject(board),
        "delay":          check_delay(board),
        "tap":            check_tap(board),
        "RTS/CTS":        check_flow(board, jumpers),
    }

    print("\n--- summary ---")
    for name, ok in results.items():
        print(f"{name:<14} {'skipped' if ok is None else 'ok' if ok else 'FAIL'}")
    return 0 if all(ok is not False for ok in results.values()) else 1
