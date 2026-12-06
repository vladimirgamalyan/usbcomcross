"""pytest fixtures for tests with the usbcomcross board.

    def test_timeout(comcross):
        with comcross.delay_frame("b", 2000):
            ...

comcross_board is a single connection for the whole session. comcross is the
same connection, but before and after each test fault injection, rules, flow and
tap are turned off and the counters are reset, so tests do not inherit each
other's faults.

Without a board, tests using these fixtures are skipped. If the board is required
(a CI test stand), pass --comcross-required, and then its absence fails the test.
The serial number for a stand with several boards is set with --comcross-serial
or COMCROSS_SERIAL.
"""

import os
from collections.abc import Iterator

import pytest

from .board import Board
from .ports import BoardNotFound


def pytest_addoption(parser: pytest.Parser) -> None:
    group = parser.getgroup("comcross", "usbcomcross board")
    group.addoption("--comcross-serial", default=os.environ.get("COMCROSS_SERIAL"),
                    help="board serial number, if there are several (or COMCROSS_SERIAL)")
    group.addoption("--comcross-required", action="store_true",
                    help="fail tests instead of skipping them when no board is connected")


@pytest.fixture(scope="session")
def comcross_board(request: pytest.FixtureRequest) -> Iterator[Board]:
    try:
        board = Board.open(request.config.getoption("comcross_serial"))
    except BoardNotFound as e:
        if request.config.getoption("comcross_required"):
            pytest.fail(str(e))
        pytest.skip(str(e))

    try:
        yield board
    finally:
        board.defaults()
        board.close()


@pytest.fixture
def comcross(comcross_board: Board) -> Iterator[Board]:
    comcross_board.defaults()
    comcross_board.clear()
    yield comcross_board
    comcross_board.defaults()
