"""Finding usbcomcross boards among the system's COM ports.

The board is a single composite USB device with three CDC interfaces. All three
ports share one VID:PID and one serial number, so boards are told apart by
serial number, and the ports of one board by interface number.
"""

from dataclasses import dataclass

from serial.tools import list_ports

VID, PID = 0x1209, 0xC0C5

# Interface numbers from usb_descriptors.c: control/data pairs come in sequence.
_ROLE_BY_INTERFACE = {0: "a", 2: "b", 4: "ctl"}


class BoardNotFound(RuntimeError):
    """No board, several boards without a serial number given, or ports not recognized."""


@dataclass(frozen=True)
class BoardPorts:
    a: str          # port A, bridge to UART0
    b: str          # port B, bridge to UART1
    ctl: str        # control port
    serial_number: str | None

    def __getitem__(self, role: str) -> str:
        return {"a": self.a, "b": self.b, "ctl": self.ctl}[role]


def _roles(ports: list) -> dict[str, str]:
    """Roles of one board's ports.

    Windows names all three ports the same, "USB Serial Device (COMxx)"; for
    usbser it does not show the interface name from the descriptor. The interface
    number is at the end of location ('1-7.3:x.2'), but Windows gives no location
    at all to the first interface of a composite device, so the port without one
    is port A. On Linux the interface names come through, and they are enough.
    """
    found: dict[str, str] = {}
    unplaced: list[str] = []

    for p in sorted(ports, key=lambda p: p.device):
        name = " ".join(filter(None, (p.description, p.product, p.interface)))
        if "port A" in name:
            found["a"] = p.device
        elif "port B" in name:
            found["b"] = p.device
        elif "control" in name:
            found["ctl"] = p.device
        else:
            try:
                found[_ROLE_BY_INTERFACE[int((p.location or "").rsplit(".", 1)[1])]] = p.device
            except (KeyError, IndexError, ValueError):
                unplaced.append(p.device)

    for role in ("a", "b", "ctl"):
        if role not in found and unplaced:
            found[role] = unplaced.pop(0)
    return found


def find_boards() -> list[BoardPorts]:
    """All connected boards whose three ports were recognized."""
    by_serial: dict[str | None, list] = {}
    for p in list_ports.comports():
        if (p.vid, p.pid) == (VID, PID):
            by_serial.setdefault(p.serial_number, []).append(p)

    boards = []
    for serial_number, ports in sorted(by_serial.items(), key=lambda kv: kv[0] or ""):
        roles = _roles(ports)
        if len(ports) == 3 and len(roles) == 3:
            boards.append(BoardPorts(roles["a"], roles["b"], roles["ctl"], serial_number))
    return boards


def find_board(serial_number: str | None = None) -> BoardPorts:
    """Ports of a board: the only connected one, or the one with the given serial number."""
    boards = find_boards()
    if serial_number is not None:
        boards = [b for b in boards if b.serial_number == serial_number]
        if not boards:
            raise BoardNotFound(f"no board with serial number {serial_number}")
    if not boards:
        raise BoardNotFound(f"usbcomcross board not found (VID:PID {VID:04X}:{PID:04X})")
    if len(boards) > 1:
        serials = ", ".join(b.serial_number or "?" for b in boards)
        raise BoardNotFound(f"several boards found ({serials}): specify a serial number")
    return boards[0]
