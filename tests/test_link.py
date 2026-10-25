import pytest

from ball_balancing.link import FW_VERSION, Link


@pytest.fixture
def link():
    lk = Link("fake")
    yield lk
    lk.close()


def test_handshake_reads_version(link):
    assert link.version == FW_VERSION


def test_ping(link):
    t_send = link.send("?")
    t_recv, text = link.expect("PONG")
    assert text.startswith("PONG ")
    assert t_recv >= t_send


@pytest.mark.parametrize(
    "cmd, reply",
    [
        ("LED 1", "OK LED 1"),
        ("A 80 200", "OK A 80.0 180.0"),  # clamped to 0-180
        ("P 10 -20.5", None),  # D <t_ms> 10.0 -20.5, checked below
        ("bogus", "ERR unknown: bogus"),
        ("LED 2", "ERR unknown: LED 2"),
    ],
)
def test_replies(link, cmd, reply):
    link.send(cmd)
    prefix = reply.split()[0] if reply else "D"
    _, text = link.expect(prefix)
    if reply is None:
        assert text.split()[2:] == ["10.0", "-20.5"]
    else:
        assert text == reply


def test_expect_times_out(link):
    assert link.expect("PONG", timeout=0.1) is None
