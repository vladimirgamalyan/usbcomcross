"""Control the usbcomcross board from Python.

    with Board.open() as board:
        board.defaults()
        with board.delay_frame("b", 1500):          # the reply from B arrives 1.5 s late
            ...
        assert board.stat().b.framing_err == 0

Board keeps the control port open and talks to it in JSON mode: exactly one
reply line per command. Tap lines arrive on the same port between replies; a
background thread parses them.
"""

from __future__ import annotations

import json
import queue
import re
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, fields
from typing import Any, Literal

import serial

from .ports import BoardPorts, find_board

Port = Literal["a", "b"]
Ports = Literal["a", "b", "both"]


class CommandError(RuntimeError):
    """The board rejected a command; the message is the board's own explanation."""


@dataclass(frozen=True)
class PortStat:
    from_usb: int = 0       # received from the host
    to_line: int = 0        # sent to the line
    from_line: int = 0      # received from the line
    to_usb: int = 0         # sent to the host
    framing_err: int = 0
    parity_err: int = 0
    break_rcvd: int = 0
    hw_overrun: int = 0     # receiver FIFO overrun
    ovf_to_line: int = 0    # did not fit in the transmit ring
    ovf_to_usb: int = 0     # did not fit in the receive ring
    flow_holds: int = 0     # times reception was held off by RTS/CTS
    frames: int = 0         # frames from the host
    dropped: int = 0        # bytes dropped by fault injection and rules
    corrupted: int = 0      # bytes corrupted
    in_flight: int = 0      # bytes currently in the rings

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> PortStat:
        return cls(**{f.name: int(data.get(f.name, 0)) for f in fields(cls)})


@dataclass(frozen=True)
class Stat:
    a: PortStat
    b: PortStat

    def __getitem__(self, port: Port) -> PortStat:
        return {"a": self.a, "b": self.b}[port]


@dataclass(frozen=True)
class RuleInfo:
    id: int
    port: Port
    match: str | None       # hex pattern, '..' matches any byte; None matches any frame
    skip: int
    times: int | None       # None means unlimited
    seen: int               # matching frames seen
    hits: int               # of them, how many the rule was applied to
    done: bool              # has fired `times` times
    action: str
    params: dict[str, int]  # ms / offset, count / offset, xor / keep


@dataclass(frozen=True)
class TapFrame:
    """A tap line: what a port sent to the line, as the other end received it."""

    direction: str          # 'a>b' or 'b>a'
    t: float                # seconds since board start, end of the first byte
    data: bytes
    flags: str              # one char per byte: '.', F framing, P parity, B BREAK, O overrun

    @property
    def has_errors(self) -> bool:
        return any(f != "." for f in self.flags)


class Tap:
    """Line traffic recorded while the board.tap() context is open."""

    def __init__(self) -> None:
        self.frames: list[TapFrame] = []
        self.skipped: dict[str, int] = {}   # direction -> bytes that did not fit in the tap buffer
        self._cond = threading.Condition()

    def _feed(self, obj: dict[str, Any]) -> None:
        with self._cond:
            direction = obj["tap"]
            if "skipped" in obj:
                self.skipped[direction] = self.skipped.get(direction, 0) + int(obj["skipped"])
            else:
                data = bytes.fromhex(obj["hex"])
                self.frames.append(TapFrame(direction, float(obj["t"]), data,
                                            obj.get("flags", "." * len(data))))
            self._cond.notify_all()

    def data(self, direction: str) -> bytes:
        """Everything that passed in one direction, concatenated: 'a>b' or 'b>a'."""
        with self._cond:
            return b"".join(f.data for f in self.frames if f.direction == direction)

    def wait(self, predicate: Callable[[Tap], bool], timeout: float = 2.0) -> bool:
        """Wait until predicate(tap) is true. Returns False on timeout."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while not predicate(self):
                left = deadline - time.monotonic()
                if left <= 0:
                    return False
                self._cond.wait(left)
            return True


class Rule:
    """A rule on the board. Used as a context manager, it is removed on exit."""

    def __init__(self, board: Board, rule_id: int, port: Port) -> None:
        self.board = board
        self.id = rule_id
        self.port = port

    def info(self) -> RuleInfo:
        for r in self.board.rules():
            if r.id == self.id:
                return r
        raise CommandError(f"rule #{self.id} no longer exists on the board")

    @property
    def hits(self) -> int:
        return self.info().hits

    def remove(self) -> None:
        try:
            self.board.command(f"rule del {self.id}")
        except CommandError:
            pass            # already removed: defaults, rules clear

    def __enter__(self) -> Rule:
        return self

    def __exit__(self, *exc: object) -> None:
        self.remove()

    def __repr__(self) -> str:
        return f"Rule(#{self.id}, port {self.port})"


_PATTERN = re.compile(r"(?:[0-9A-Fa-f]{2}|\.\.){1,16}")


def _pattern(match: bytes | str | None) -> str | None:
    if match is None:
        return None
    if isinstance(match, (bytes, bytearray)):
        text = bytes(match).hex()
    else:
        text = match.replace(" ", "")
    if not _PATTERN.fullmatch(text):
        raise ValueError(f"pattern must be up to 16 hex bytes, '..' matches any byte: {match!r}")
    return text


class Board:
    """Connection to the board through the control port."""

    def __init__(self, ports: BoardPorts, timeout: float = 3.0) -> None:
        self.ports = ports
        self.timeout = timeout

        self._responses: queue.Queue[dict[str, Any]] = queue.Queue()
        self._taps: list[Tap] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()

        self._ctl = serial.Serial(ports.ctl, 115200, timeout=0.05)
        self._reader = threading.Thread(target=self._read_loop, name="comcross-ctl", daemon=True)
        self._reader.start()

        # Opening the port resets the board to text mode and prints a banner;
        # neither it nor the command echo is JSON, so the reader thread skips them.
        self.command("mode json")

    @classmethod
    def open(cls, serial_number: str | None = None, timeout: float = 3.0) -> Board:
        """Find the board (the only one, or by serial number) and connect."""
        return cls(find_board(serial_number), timeout)

    def close(self) -> None:
        self._stop.set()
        self._reader.join(timeout=1)
        self._ctl.close()

    def __enter__(self) -> Board:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # ------------------------------------------------------------------
    # Talking to the board

    def _read_loop(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._ctl.read(self._ctl.in_waiting or 1)
            except (serial.SerialException, OSError):
                return          # port closed or board dropped off the bus
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.strip()
                if not line.startswith(b"{"):
                    continue
                try:
                    obj = json.loads(line)
                except ValueError:
                    continue
                if "tap" in obj:
                    for tap in list(self._taps):
                        tap._feed(obj)
                else:
                    self._responses.put(obj)

    def command(self, line: str, timeout: float | None = None) -> dict[str, Any]:
        """A control port command, as listed in help. Returns the parsed JSON reply."""
        with self._lock:
            while not self._responses.empty():      # a late reply to the previous command
                self._responses.get_nowait()
            self._ctl.write((line + "\r").encode())
            try:
                reply = self._responses.get(timeout=timeout or self.timeout)
            except queue.Empty:
                raise TimeoutError(f"board did not reply to '{line}'") from None
        if not reply.get("ok"):
            raise CommandError(f"{line}: {reply.get('error', 'error without description')}")
        return reply

    # ------------------------------------------------------------------
    # State

    def info(self) -> dict[str, str]:
        """Firmware version and board serial number."""
        reply = self.command("info")
        return {"version": reply["version"], "board": reply["board"]}

    def stat(self) -> Stat:
        data = self.command("stat")["stat"]
        return Stat(PortStat.from_json(data["a"]), PortStat.from_json(data["b"]))

    def cfg(self) -> dict[str, Any]:
        return self.command("cfg")["cfg"]

    def clear(self) -> None:
        """Reset the stat counters."""
        self.command("clear")

    def defaults(self) -> None:
        """Turn off fault injection, rules, flow and tap; set gap to 5 ms. Counters are kept."""
        self.command("defaults")

    def selftest(self) -> dict[str, bool]:
        return self.command("selftest", timeout=5)["selftest"]

    def wires(self) -> dict[str, Any]:
        """Wiring check of GP0-GP8: {'ok': bool, 'faults': [{'kind': 'short', 'pins': [0, 1]}, ...]}."""
        return self.command("wires", timeout=5)["wires"]

    # ------------------------------------------------------------------
    # Random fault injection

    def seed(self, value: int) -> None:
        """Reseed the generators: same traffic gets the same faults on the same bytes."""
        self.command(f"seed {int(value)}")

    def drop(self, port: Ports, ppm: int) -> None:
        self.command(f"drop {port} {int(ppm)}")

    def corrupt(self, port: Ports, ppm: int) -> None:
        self.command(f"corrupt {port} {int(ppm)}")

    def delay(self, port: Ports, ms: int) -> None:
        self.command(f"delay {port} {int(ms)}")

    def jitter(self, port: Ports, ms: int) -> None:
        self.command(f"jitter {port} {int(ms)}")

    def gap(self, port: Ports, ms: int) -> None:
        """USB idle gap after which a new frame starts."""
        self.command(f"gap {port} {int(ms)}")

    def flow(self, port: Ports, on: bool) -> None:
        self.command(f"flow {port} {'on' if on else 'off'}")

    def send_break(self, port: Port, ms: int) -> None:
        self.command(f"break {port} {int(ms)}")

    # ------------------------------------------------------------------
    # Rules: a fault in a specific frame

    def rule(self, port: Port, action: str, *args: int, match: bytes | str | None = None,
             skip: int = 0, times: int | None = 1) -> Rule:
        """A rule as in the rule command. delay_frame, drop_frame and the others are handier."""
        words = ["rule", port]
        if (pattern := _pattern(match)) is not None:
            words += ["match", pattern]
        if skip:
            words += ["skip", str(int(skip))]
        words += ["always"] if times is None else ["times", str(int(times))]
        words += [action, *(str(int(a)) for a in args)]
        return Rule(self, int(self.command(" ".join(words))["id"]), port)

    def delay_frame(self, port: Port, ms: int, **when: Any) -> Rule:
        """Delay the whole frame written to port by ms."""
        return self.rule(port, "delay", ms, **when)

    def drop_frame(self, port: Port, offset: int = 0, count: int = 0, **when: Any) -> Rule:
        """Drop the whole frame, or count bytes from offset (count=0 means to the end)."""
        args = (offset, count) if count else ((offset,) if offset else ())
        return self.rule(port, "drop", *args, **when)

    def corrupt_byte(self, port: Port, offset: int, xor: int = 0x01, **when: Any) -> Rule:
        """Corrupt the frame byte at offset by XOR with a mask."""
        return self.rule(port, "corrupt", offset, xor, **when)

    def cut_frame(self, port: Port, keep: int, **when: Any) -> Rule:
        """Truncate the frame: pass only the first keep bytes."""
        return self.rule(port, "cut", keep, **when)

    def rules(self) -> list[RuleInfo]:
        result = []
        for r in self.command("rules")["rules"]:
            params = {k: int(v) for k, v in r.items() if k in ("ms", "offset", "count", "xor", "keep")}
            result.append(RuleInfo(
                id=int(r["id"]), port=r["port"], match=r["match"], skip=int(r["skip"]),
                times=int(r["times"]) or None, seen=int(r["seen"]), hits=int(r["hits"]),
                done=bool(r["done"]), action=r["action"], params=params,
            ))
        return result

    def clear_rules(self) -> None:
        self.command("rules clear")

    # ------------------------------------------------------------------
    # Traffic

    def tap(self, port: Ports = "both", settle: float = 0.1) -> _TapContext:
        """Record what port sends to the line:

            with board.tap("a") as t:
                ...
            t.data("a>b")

        On exit, recording continues for settle seconds to catch the tail: a tap
        line is emitted when the frame on the line has ended.
        """
        return _TapContext(self, port, settle)

    def serial(self, port: Port, baudrate: int = 115200, **kwargs: Any) -> serial.Serial:
        """Open the board's port A or B with pyserial."""
        kwargs.setdefault("timeout", 1)
        return serial.Serial(self.ports[port], baudrate, **kwargs)


class _TapContext:
    def __init__(self, board: Board, port: Ports, settle: float) -> None:
        self.board, self.port, self.settle = board, port, settle
        self.tap = Tap()

    def __enter__(self) -> Tap:
        self.board._taps.append(self.tap)
        self.board.command(f"tap {self.port} on")
        return self.tap

    def __exit__(self, *exc: object) -> None:
        time.sleep(self.settle)
        try:
            self.board.command(f"tap {self.port} off")
        finally:
            self.board._taps.remove(self.tap)
