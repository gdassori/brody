"""The examples and the tables of docs/campaign/body-protocol.md, checked against the C codec (body/src/codec.c) and the
names of the body: a page that says something the code does not do fails here. Each example is marked in the page by a
comment line, `<!-- example: KIND -->`, before its fenced block:
  in ok                      a text of the server that the codec takes
  in error CODE [FIELD]      a text that it refuses with this code (and names this member)
  out                        a state, a telemetry or an event of the body: the codec writes the same object, with the same members in the same order
  out hello / out error      the answer to a hello, an error message"""
import json
import pathlib
import re
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import bodycodec as codec  # noqa: E402
import brodylib as bl  # noqa: E402

DOC = pathlib.Path(__file__).resolve().parents[2] / "docs" / "campaign" / "body-protocol.md"
TEXT = DOC.read_text()
EXAMPLES = re.findall(r"<!-- example: ([^>]*?) -->\n```json\n(.*?)\n```", TEXT, re.S)


def section(title):
    m = re.search(r"^#{2,3} %s\n(.*?)(?=^#{2,3} |\Z)" % re.escape(title), TEXT, re.S | re.M)
    assert m, title
    return m.group(1)


def table_names(body, column=0):
    """The backticked words of one column of the first table of a section (a cell may hold several)."""
    names, started = [], False
    for line in body.splitlines():
        if started and not line.startswith("|"):
            break
        if line.startswith("|") and not line.startswith("|---"):
            started = True
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            names.extend(re.findall(r"`([^`]+)`", cells[column]))
    return names


def msgout_from(obj):
    m = bl.MsgOut()
    m.kind = {"state": bl.MSG_STATE, "telemetry": bl.MSG_TELEMETRY, "event": bl.MSG_EVENT}[obj["t"]]
    m.time_us = obj["time_us"]
    m.state = bl.STATE_NAMES.index(obj["state"])
    if obj["t"] == "event":
        m.event = bl.REPORT_NAMES.index(obj["event"])
        m.servo = obj["servo"] or 0
        m.bus = -1 if obj["bus"] is None else obj["bus"]
        return m
    m.moving = int(obj["moving"])
    m.fault = 0 if obj["fault"] is None else bl.REPORT_NAMES.index(obj["fault"])
    if obj["t"] == "telemetry":
        for k in ("voltage_v", "hottest_c", "hottest_servo", "overruns", "sensors", "roll_sensed_rad", "pitch_sensed_rad"):
            setattr(m, k, obj[k])
        for k in ("contact", "load", "cycle_us", "failed_packets", "pressure_kpa", "foot_touch", "foot_trusted", "foot_saturated"):
            for i, v in enumerate(obj[k]):
                getattr(m, k)[i] = v
        if obj["cop_mm"] is not None:
            m.cop_x_mm, m.cop_y_mm, m.cop_valid = obj["cop_mm"][0], obj["cop_mm"][1], 1
        m.feet_age_us = 0xFFFFFFFF if obj["feet_age_us"] is None else obj["feet_age_us"]
        m.imu_age_us = 0xFFFFFFFF if obj["imu_age_us"] is None else obj["imu_age_us"]
    return m


def test_the_page_has_its_examples():
    assert len(EXAMPLES) >= 15
    kinds = {" ".join(k.split()[:2]) for k, _ in EXAMPLES} | {k for k, _ in EXAMPLES}
    for needed in ("in ok", "in error", "out", "out hello", "out error"):
        assert needed in kinds, needed
    for t in ("hello", "stand", "twist", "pose", "stop", "state", "telemetry", "event", "error"):
        assert any('"t":"%s"' % t in body for _, body in EXAMPLES), "no example of %s" % t


@pytest.mark.parametrize("kind,body", EXAMPLES, ids=[b.splitlines()[0][:60] for _, b in EXAMPLES])
def test_example(kind, body):
    words = kind.split()
    if words[:2] == ["in", "ok"]:
        d = codec.decode(body)
        assert d.kind == json.loads(body)["t"]
    elif words[:2] == ["in", "error"]:
        with pytest.raises(codec.Refused) as e:
            codec.decode(body)
        assert e.value.code == words[2]
        assert e.value.field == (words[3] if len(words) > 3 else "")
    elif words == ["out"]:
        obj = json.loads(body)
        text = codec.encode(msgout_from(obj))
        assert json.loads(text) == obj, "the codec writes %s" % text
        assert list(json.loads(text)) == list(obj), "the members are not in the order of the codec"
    elif words == ["out", "hello"]:
        obj = json.loads(body)
        assert json.loads(codec.encode_hello(obj["role"] == "watch", obj["body"], obj["time_us"])) == obj
    elif words == ["out", "error"]:
        obj = json.loads(body)
        assert json.loads(codec.encode_error(obj["code"], obj.get("field"))) == obj
    else:
        pytest.fail("an example of a kind that this test does not know: %r" % kind)


def example_of(t):
    return next(json.loads(b) for k, b in EXAMPLES if k == "out" and '"t":"%s"' % t in b)


@pytest.mark.parametrize("t", ["state", "telemetry", "event"])
def test_the_table_of_a_message_names_its_members(t):
    listed = set(table_names(section("`%s`" % t)))
    listed.discard("t")
    listed.discard("v")
    assert listed == set(example_of(t)) - {"t", "v"}


def test_the_tables_of_names_are_the_names_of_the_body():
    err = "| `code` | Meaning |" + section("`error`").split("| `code` | Meaning |")[1]
    assert table_names(err) == ["code"] + codec.CODE_NAMES[1:]
    ev = "| `event` | When |" + section("`event`").split("| `event` | When |")[1]
    assert table_names(ev) == ["event"] + bl.REPORT_NAMES[1:]
    states = table_names(section("The states"))[: len(bl.STATE_NAMES)]
    assert states == bl.STATE_NAMES
    server_messages = table_names(section("Messages of the server to the body"))
    assert server_messages[:6] == ["hello", "stand", "sit", "twist", "pose", "stop"]


def test_the_ranges_of_the_page_are_the_ranges_of_the_codec():
    def twist(vx=0.0, wz=0.0):
        return codec.decode('{"t":"twist","v":1,"vx":%r,"vy":0,"wz":%r}' % (vx, wz))
    twist(1.0, 3.0)
    twist(-1.0, -3.0)
    for kw in ({"vx": 1.001}, {"wz": 3.001}):
        with pytest.raises(codec.Refused):
            twist(**kw)
    assert "from -1.0 to 1.0 m/s" in TEXT and "from -3.0 to 3.0 rad/s" in TEXT and "from 0.0 to 0.3 m" in TEXT
    assert "At most 1024 bytes" in TEXT and codec.MAX_TEXT == 1024
