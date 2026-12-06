"""Rules, seed and tap on a live board. Without a board the tests are skipped.

They also serve as examples of how tests of other software look with the comcross fixture.
"""

import time

import pytest

from comcross import CommandError

# Frames are separated by a USB pause longer than gap (5 ms by default). The
# tests pause between writes with a margin for USB and scheduler latency.
FRAME_PAUSE = 0.05


@pytest.fixture
def link(comcross):
    """Ports A and B at 115200, open for the duration of the test."""
    a = comcross.serial("a", 115200, timeout=0.05)
    b = comcross.serial("b", 115200, timeout=0.05)
    a.reset_input_buffer()
    b.reset_input_buffer()
    yield a, b
    a.close()
    b.close()


def read_for(port, seconds: float) -> bytes:
    """Everything that arrived on the port within seconds."""
    got, deadline = b"", time.monotonic() + seconds
    while time.monotonic() < deadline:
        got += port.read(4096)
    return got


def exchange(src, dst, frames: list[bytes], wait: float = 0.2) -> list[bytes]:
    """Send frames one by one and collect what arrived after each."""
    result = []
    for frame in frames:
        src.write(frame)
        src.flush()
        result.append(read_for(dst, wait))
        time.sleep(FRAME_PAUSE)
    return result


def test_drop_bytes_in_second_frame(comcross, link):
    a, b = link
    rule = comcross.drop_frame("a", offset=1, count=2, skip=1)

    got = exchange(a, b, [bytes.fromhex("1011121314"), bytes.fromhex("2021222324"), bytes.fromhex("3031323334")])

    assert got == [bytes.fromhex("1011121314"), bytes.fromhex("202324"), bytes.fromhex("3031323334")]
    info = rule.info()
    assert (info.seen, info.hits, info.done) == (2, 1, True)
    assert comcross.stat().a.frames == 3


def test_drop_whole_frames(comcross, link):
    a, b = link
    comcross.drop_frame("a", times=2)

    got = exchange(a, b, [b"one", b"two", b"three"])

    assert got == [b"", b"", b"three"]
    assert comcross.stat().a.dropped == 6


def test_cut_frame(comcross, link):
    a, b = link
    comcross.cut_frame("a", keep=2)

    assert exchange(a, b, [b"hello"]) == [b"he"]


def test_corrupt_only_matching_frames(comcross, link):
    a, b = link
    comcross.corrupt_byte("a", 3, xor=0x80, match="01..10", times=None)

    got = exchange(a, b, [bytes.fromhex("01551000"), bytes.fromhex("01551100"), bytes.fromhex("01AA1001")])

    assert got == [bytes.fromhex("01551080"), bytes.fromhex("01551100"), bytes.fromhex("01AA1081")]


def test_delay_only_matching_frames(comcross, link):
    a, b = link
    comcross.delay_frame("b", 400, match=b"\x01\x03", times=None)

    def latency(frame: bytes) -> float:
        t0 = time.perf_counter()
        b.write(frame)
        got = b""
        while len(got) < len(frame) and time.perf_counter() - t0 < 2:
            got += a.read(len(frame) - len(got))
        assert got == frame
        return time.perf_counter() - t0

    fast = latency(bytes.fromhex("0203000A"))
    time.sleep(FRAME_PAUSE)
    slow = latency(bytes.fromhex("0103000A"))

    assert fast < 0.2
    assert 0.4 <= slow < 0.6


def test_seed_repeats_random_drops(comcross, link):
    a, b = link
    payload = bytes(range(200))

    def run(seed: int) -> bytes:
        comcross.seed(seed)
        comcross.drop("a", 300_000)
        try:
            return exchange(a, b, [payload], wait=0.3)[0]
        finally:
            comcross.drop("a", 0)

    first, again, other = run(42), run(42), run(43)

    assert 80 < len(first) < 200
    assert first == again
    assert first != other


def test_tap_sees_what_the_rule_did(comcross, link):
    a, b = link
    comcross.corrupt_byte("a", 0, xor=0xFF)

    with comcross.tap("a") as tap:
        exchange(a, b, [bytes.fromhex("0F1122")])
        assert tap.wait(lambda t: len(t.data("a>b")) >= 3)

    assert tap.data("a>b") == bytes.fromhex("F01122")
    assert not any(f.has_errors for f in tap.frames)


def test_rule_context_removes_rule(comcross):
    with comcross.drop_frame("a", match="AA", times=None) as rule:
        listed = {r.id: r for r in comcross.rules()}
        assert listed[rule.id].match == "AA"
        assert listed[rule.id].times is None
    assert rule.id not in {r.id for r in comcross.rules()}


def test_bad_commands_are_rejected(comcross):
    with pytest.raises(CommandError, match="bogus"):
        comcross.command("rule a bogus")
    with pytest.raises(CommandError):
        comcross.command("drop a 2000000")
    with pytest.raises(ValueError):
        comcross.drop_frame("a", match="0G")
