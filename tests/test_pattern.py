"""Building commands without a board: rule patterns and arguments."""

import pytest

from comcross.board import Board, _pattern


def test_pattern_from_bytes_and_text():
    assert _pattern(b"\x01\x03") == "0103"
    assert _pattern("01 03 .. 10") == "0103..10"
    assert _pattern(None) is None


@pytest.mark.parametrize("bad", ["", "0", "0G", "." , "00" * 17])
def test_pattern_rejects_garbage(bad):
    with pytest.raises(ValueError):
        _pattern(bad)


class FakeBoard(Board):
    """A Board without a port: records commands and replies like the board."""

    def __init__(self):
        self.sent = []

    def command(self, line, timeout=None):
        self.sent.append(line)
        return {"ok": True, "id": 7}


def test_rule_command_line():
    board = FakeBoard()

    board.drop_frame("b", offset=2, count=3, match=b"\xaa", skip=1, times=None)
    board.drop_frame("a")
    board.corrupt_byte("a", 4)
    board.delay_frame("a", 250, times=3)
    rule = board.cut_frame("b", keep=6)

    assert board.sent == [
        "rule b match aa skip 1 always drop 2 3",
        "rule a times 1 drop",
        "rule a times 1 corrupt 4 1",
        "rule a times 3 delay 250",
        "rule b times 1 cut 6",
    ]
    assert (rule.id, rule.port) == (7, "b")
