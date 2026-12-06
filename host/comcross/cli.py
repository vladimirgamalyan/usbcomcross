"""Command-line utility for the usbcomcross board.

    uv run comcross list              which COM ports the boards provide
    uv run comcross ctl stat          send a command to the control port, print the text reply
    uv run comcross tap [a|b|both]    timestamped line traffic, until Ctrl+C
    uv run comcross test              acceptance test: integrity, timing, errors, fault injection
    uv run comcross soak --minutes 60 long full-duplex soak test, every packet verified
"""

import argparse
import sys
import time

import serial

from . import hwtest, soak
from .board import Board
from .ports import BoardNotFound, find_board, find_boards


def ctl_text(port: str, command: str) -> str:
    """Send a command in text mode, as from a terminal. The reply runs up to the prompt."""
    with serial.Serial(port, 115200, timeout=0.2) as s:
        s.read(4096)                        # banner
        s.write((command + "\r").encode())
        s.flush()

        out, deadline = b"", time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                chunk = s.read(4096)
            except serial.SerialException:
                break                       # reset and bootsel: the board leaves the bus before the prompt
            if chunk:
                out += chunk
                if out.rstrip().endswith(b">"):
                    break
            elif out:
                break

    text = out.decode("utf-8", "replace").replace("\r", "")
    lines = text.split("\n")
    if lines and lines[0].strip() == command:   # echo
        lines = lines[1:]
    return "\n".join(ln for ln in lines if ln.strip() not in ("", ">")).rstrip()


def tap_text(port: str, which: str) -> None:
    """Show line traffic until interrupted."""
    with serial.Serial(port, 115200, timeout=0.2) as ctl:
        ctl.read(4096)
        ctl.write(f"tap {which} on\r".encode())
        print("Ctrl+C to stop", file=sys.stderr)
        try:
            while True:
                if chunk := ctl.read(4096):
                    sys.stdout.write(chunk.decode("utf-8", "replace").replace("\r", "").replace("> ", ""))
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass
        finally:
            ctl.write(f"tap {which} off\r".encode())
            ctl.flush()


def main() -> int:
    ap = argparse.ArgumentParser(prog="comcross", description="utility for the usbcomcross board")
    ap.add_argument("--serial", help="board serial number, if several boards are connected")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="list boards and their ports")
    p_ctl = sub.add_parser("ctl", help="send a command to the control port")
    p_ctl.add_argument("words", nargs="+")
    p_tap = sub.add_parser("tap", help="show line traffic until Ctrl+C")
    p_tap.add_argument("which", nargs="?", default="both", choices=("a", "b", "both"),
                       help="whose traffic: what port A, port B or both sent (default: both)")
    sub.add_parser("test", help="board acceptance test")
    p_soak = sub.add_parser("soak", help="long full-duplex soak test, every packet verified")
    p_soak.add_argument("--minutes", type=float, default=60, help="how long to run (default: 60)")
    p_soak.add_argument("--bauds", default="9600,115200,921600",
                        help="comma-separated phase baud rates; time is split 1:2:3..., faster ones get more")
    p_soak.add_argument("--seed", type=int, default=1, help="packet generator seed")
    p_soak.add_argument("--log-every", type=float, default=60, help="progress print interval, s")
    args = ap.parse_args()

    if args.cmd == "list":
        boards = find_boards()
        if not boards:
            print("no usbcomcross boards found", file=sys.stderr)
            return 1
        for b in boards:
            print(f"board {b.serial_number}: port A {b.a}, port B {b.b}, control {b.ctl}")
        return 0

    try:
        ports = find_board(args.serial)
    except BoardNotFound as e:
        print(e, file=sys.stderr)
        return 1

    if args.cmd == "ctl":
        print(ctl_text(ports.ctl, " ".join(args.words)))
        return 0
    if args.cmd == "tap":
        tap_text(ports.ctl, args.which)
        return 0

    with Board(ports) as board:
        if args.cmd == "soak":
            bauds = [int(b) for b in args.bauds.split(",")]
            return soak.run(board, args.minutes, bauds, args.seed, args.log_every)
        return hwtest.run(board)


if __name__ == "__main__":
    sys.exit(main())
