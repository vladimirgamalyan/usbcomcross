"""Long soak test: `comcross soak`.

Both ports stream packets into each other at full line speed at the same time,
and the other side parses them on the fly. A packet is a header, sequence number,
length, random data and CRC32, so every loss, corruption, duplicate and reorder
is visible, and the run does not stop at the first error.

The time is split into phases by baud rate. Between phases transmission stops and
drains completely, the baud rate changes, and the board counters are reconciled
with what the host counted: sent to the line by one port equals received from
the line by the other, byte for byte. Every 10 seconds the board's error counters
must stay at zero.
"""

import random
import struct
import threading
import time
import zlib
from dataclasses import dataclass, field

import serial

from .board import Board, Stat

MAGIC = b"\xa5\x5a"
HEADER = struct.Struct("<2sIB")     # magic, sequence number, data length
TRAILER = struct.Struct("<I")       # CRC32 of header and data

# Board counters that must stay at zero on a healthy line.
ERROR_COUNTERS = ("framing_err", "parity_err", "break_rcvd", "hw_overrun", "ovf_to_line", "ovf_to_usb")

# Markers in failure and problem messages that run() and run_phase() look for.
PORT_LOST = "port lost"
HOST_SENT = "host sent"


def make_packet(seq: int, payload: bytes) -> bytes:
    head = HEADER.pack(MAGIC, seq, len(payload))
    return head + payload + TRAILER.pack(zlib.crc32(head + payload))


@dataclass
class Direction:
    """One side of the duplex: who writes, who reads, and what was counted."""

    name: str                       # 'A>B'
    sent_packets: int = 0
    sent_bytes: int = 0
    recv_packets: int = 0
    recv_bytes: int = 0             # bytes that reached the host, junk included
    lost: int = 0                   # sequence numbers missed
    corrupt: int = 0                # CRC mismatch
    reordered: int = 0              # number lower than expected: duplicate or reorder
    junk_bytes: int = 0             # bytes outside packets
    stalls: int = 0                 # a write did not complete within write_timeout
    next_seq: int = 0
    failures: list[str] = field(default_factory=list)

    @property
    def errors(self) -> int:
        return self.lost + self.corrupt + self.reordered + self.junk_bytes + self.stalls


class Parser:
    def __init__(self, d: Direction) -> None:
        self.d = d
        self.buf = bytearray()

    def feed(self, chunk: bytes) -> None:
        d, buf = self.d, self.buf
        d.recv_bytes += len(chunk)
        buf += chunk

        while True:
            start = buf.find(MAGIC)
            if start < 0:
                keep = 1 if buf.endswith(MAGIC[:1]) else 0
                d.junk_bytes += len(buf) - keep
                del buf[:len(buf) - keep]
                return
            if start:
                d.junk_bytes += start
                del buf[:start]
            if len(buf) < HEADER.size:
                return
            _, seq, length = HEADER.unpack_from(buf)
            total = HEADER.size + length + TRAILER.size
            if len(buf) < total:
                return

            (crc,) = TRAILER.unpack_from(buf, HEADER.size + length)
            if crc != zlib.crc32(buf[:HEADER.size + length]):
                # The magic may have been inside the data of a corrupted packet:
                # look for the next one from the next byte, not past the "length".
                d.corrupt += 1
                d.junk_bytes += 1
                del buf[:1]
                continue

            if seq > d.next_seq:
                d.lost += seq - d.next_seq
                d.failures.append(f"{d.name}: {seq - d.next_seq} packets lost before #{seq}")
            elif seq < d.next_seq:
                d.reordered += 1
                d.failures.append(f"{d.name}: packet #{seq} arrived after #{d.next_seq - 1}")
            if seq >= d.next_seq:
                d.next_seq = seq + 1
            d.recv_packets += 1
            del buf[:total]


def writer(port: serial.Serial, d: Direction, rng: random.Random, stop: threading.Event,
           seq_start: int) -> None:
    seq = seq_start
    while not stop.is_set():
        # A batch of packets per write: at a megabaud the host could not keep up
        # with one packet per write; at 9600 the batch is throttled by the line anyway.
        batch = b"".join(make_packet(seq + i, rng.randbytes(rng.randint(1, 200))) for i in range(8))
        try:
            port.write(batch)
        except serial.SerialTimeoutException:
            d.stalls += 1
            d.failures.append(f"{d.name}: write stalled for over {port.write_timeout} s at packet #{seq}")
            return
        except serial.SerialException as e:
            d.failures.append(f"{d.name}: {PORT_LOST} while writing: {e}")
            return
        seq += 8
        d.sent_packets += 8
        d.sent_bytes += len(batch)


def reader(port: serial.Serial, parser: Parser, stop: threading.Event) -> None:
    while not stop.is_set():
        try:
            chunk = port.read(port.in_waiting or 1)
        except serial.SerialException as e:
            parser.d.failures.append(f"{parser.d.name}: {PORT_LOST} while reading: {e}")
            return
        if chunk:
            parser.feed(chunk)


def check_board(stat: Stat, when: str) -> list[str]:
    problems = []
    for port in ("a", "b"):
        s = stat[port]
        for name in ERROR_COUNTERS:
            if value := getattr(s, name):
                problems.append(f"{when}: port {port.upper()} {name} = {value}")
    return problems


def fmt_bytes(n: int) -> str:
    return f"{n / 1e6:.1f} MB" if n >= 1e6 else f"{n / 1e3:.0f} KB"


def run_phase(board: Board, baud: int, seconds: float, dirs: dict[str, Direction],
              rngs: dict[str, random.Random], log_every: float) -> list[str]:
    problems: list[str] = []
    ab, ba = dirs["A>B"], dirs["B>A"]
    start_sent = {k: (d.sent_bytes, d.recv_bytes) for k, d in dirs.items()}

    board.clear()
    a = board.serial("a", baud, timeout=0.05, write_timeout=10)
    b = board.serial("b", baud, timeout=0.05, write_timeout=10)
    a.reset_input_buffer()
    b.reset_input_buffer()

    stop_write, stop_read = threading.Event(), threading.Event()
    threads = [
        threading.Thread(target=writer, args=(a, ab, rngs["A>B"], stop_write, ab.next_seq), daemon=True),
        threading.Thread(target=writer, args=(b, ba, rngs["B>A"], stop_write, ba.next_seq), daemon=True),
    ]
    readers = [
        threading.Thread(target=reader, args=(b, Parser(ab), stop_read), daemon=True),
        threading.Thread(target=reader, args=(a, Parser(ba), stop_read), daemon=True),
    ]
    # Sequence numbers continue across phases: the writer starts from the reader's
    # next_seq, which by now equals the number of packets already sent.
    for t in readers + threads:
        t.start()

    t0 = time.monotonic()
    next_poll = next_log = t0
    try:
        while (now := time.monotonic()) - t0 < seconds:
            if now >= next_poll:
                problems += check_board(board.stat(), f"{baud} baud, {now - t0:.0f} s")
                next_poll = now + 10
            if now >= next_log:
                elapsed = now - t0
                print(f"  {baud:>6} baud  {elapsed:5.0f} s  "
                      f"A>B {fmt_bytes(ab.sent_bytes - start_sent['A>B'][0]):>9} "
                      f"B>A {fmt_bytes(ba.sent_bytes - start_sent['B>A'][0]):>9}  "
                      f"host errors {ab.errors + ba.errors}, board {len(problems)}", flush=True)
                next_log = now + log_every
            if not all(t.is_alive() for t in threads):
                break
            time.sleep(0.2)
    finally:
        stop_write.set()
        for t in threads:
            t.join(timeout=15)

        # Drain: everything sent must arrive before the baud rate changes.
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and any(d.next_seq < d.sent_packets for d in dirs.values()):
            time.sleep(0.1)
        time.sleep(0.3)
        stop_read.set()
        for t in readers:
            t.join(timeout=2)
        a.close()
        b.close()

    for d in dirs.values():
        if d.next_seq < d.sent_packets:
            d.lost += d.sent_packets - d.next_seq
            d.failures.append(f"{d.name}: {d.sent_packets - d.next_seq} packets missing at the end of the {baud} phase")
            d.next_seq = d.sent_packets

    # Reconcile with the board: what the host sent is what one port received from
    # USB and sent to the line, and exactly what the other port received from the
    # line and passed to the host.
    stat = board.stat()
    problems += check_board(stat, f"{baud} baud, end of phase")
    for src, dst, d in (("a", "b", ab), ("b", "a", ba)):
        host_sent = d.sent_bytes - start_sent[d.name][0]
        host_recv = d.recv_bytes - start_sent[d.name][1]
        chain = (host_sent, stat[src].from_usb, stat[src].to_line, stat[dst].from_line, stat[dst].to_usb, host_recv)
        if len(set(chain)) != 1:
            problems.append(f"{baud} baud, {d.name}: {HOST_SENT} {chain[0]}, port received from USB {chain[1]}, "
                            f"to line {chain[2]}, from line {chain[3]}, to host {chain[4]}, host received {chain[5]}")
    print(f"  {baud:>6} baud  end of phase: A>B {fmt_bytes(ab.sent_bytes - start_sent['A>B'][0])}, "
          f"B>A {fmt_bytes(ba.sent_bytes - start_sent['B>A'][0])}, reconciliation with board "
          f"{'matched' if not [p for p in problems if HOST_SENT in p] else 'MISMATCH'}", flush=True)
    return problems


def run(board: Board, minutes: float, bauds: list[int], seed: int, log_every: float = 60) -> int:
    info = board.info()
    print(f"usbcomcross {info['version']}, board {info['board']}")
    board.defaults()

    weights = list(range(1, len(bauds) + 1))        # faster runs longer: that is where the load is
    plan = [(baud, minutes * 60 * w / sum(weights)) for baud, w in zip(bauds, weights, strict=True)]
    print("phases: " + ", ".join(f"{baud} baud {sec / 60:.1f} min" for baud, sec in plan) + f", seed {seed}\n")

    dirs = {"A>B": Direction("A>B"), "B>A": Direction("B>A")}
    rngs = {"A>B": random.Random(seed * 2 + 1), "B>A": random.Random(seed * 2 + 2)}
    problems: list[str] = []
    started = time.monotonic()

    for baud, seconds in plan:
        phase_started = time.monotonic()
        try:
            problems += run_phase(board, baud, seconds, dirs, rngs, log_every)
        except (serial.SerialException, TimeoutError, OSError) as e:
            # The board dropped off the bus: the report matters more than the
            # traceback, as it shows how long the run went clean and when it broke.
            problems.append(f"board stopped responding at second {time.monotonic() - phase_started:.0f} "
                            f"of the {baud} baud phase ({(time.monotonic() - started) / 60:.1f} min from start): {e}")
            print(f"  run aborted: {problems[-1]}", flush=True)
            break
        if any(d.stalls for d in dirs.values()) or any(PORT_LOST in f for d in dirs.values() for f in d.failures):
            print("  run aborted: a port stalled or was lost", flush=True)
            break

    total = time.monotonic() - started
    failures = [f for d in dirs.values() for f in d.failures] + problems

    print(f"\n--- summary for {total / 60:.1f} min ---")
    for d in dirs.values():
        print(f"{d.name}: sent {d.sent_packets} packets / {fmt_bytes(d.sent_bytes)}, received {d.recv_packets}; "
              f"lost {d.lost}, corrupt {d.corrupt}, out of order {d.reordered}, junk {d.junk_bytes} bytes, "
              f"write stalls {d.stalls}")
    if failures:
        print(f"\nPROBLEMS ({len(failures)}):")
        for f in failures[:50]:
            print(f"  {f}")
        if len(failures) > 50:
            print(f"  ... and {len(failures) - 50} more")
    ok = not failures and all(d.recv_packets == d.sent_packets for d in dirs.values())
    print(f"\n{'ok' if ok else 'FAIL'}")
    return 0 if ok else 1
