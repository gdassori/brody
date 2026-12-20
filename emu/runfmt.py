"""The encoder of a run's trace.json, shared by the fixture (emu/site/make-fixture.py) and the emulator
(emu/run.py): the layout of a frame, the delta coding and the text of the file, as docs/campaign/run-json.md
writes them. Standard library only."""
import json

RATE = 20                       # frames a second
MAX_SUPPORT = 8
MAX_PEOPLE = 1
LAYOUT = [  # name, size, delta
    ("t_ms", 1, False), ("pose", 6, True), ("corners", 12, True), ("head", 3, True),
    ("legs", 96, True), ("touch", 8, False), ("com", 3, True),
    ("support", 1 + 2 * MAX_SUPPORT, False), ("people_present", MAX_PEOPLE, False),
    ("people", 3 * MAX_PEOPLE, True),
]
# The fields of a run that records the senses, after the ones above (run-json.md, "The senses"): all five or none.
SENSES_LAYOUT = [("touch_sensed", 8, False), ("trusted", 8, False), ("cop_sensed", 3, False),
                 ("pressure_sensed", 8, False), ("at_end_of_scale", 8, False)]


def layout(senses):
    return LAYOUT + SENSES_LAYOUT if senses else LAYOUT


def delta_encode(frames, senses=False):
    offs, o = [], 0
    for _, size, delta in layout(senses):
        offs.append((o, size, delta))
        o += size
    out, prev = [], None
    for fr in frames:
        row = []
        for o, size, delta in offs:
            seg = fr[o:o + size]
            if delta and prev is not None:
                seg = [a - b for a, b in zip(seg, prev[o:o + size])]
            row += seg
        out.append(row)
        prev = fr
    return out


def trace_text(leg_names, frames, senses=False):
    """The text of trace.json for absolute frames (integers, the layout above, with the fields of the senses if
    `senses`) and the names of the 8 legs."""
    head = {
        "schema": 1,
        "rate_hz": RATE,
        "frame_count": len(frames),
        "units": {"time": "ms", "length": "0.1 mm", "angle": "0.01 deg"},
        "legs": list(leg_names),
        "leg_points": ["coxa", "femur", "tibia", "foot"],
        "max_support": MAX_SUPPORT,
        "max_people": MAX_PEOPLE,
        "layout": [{"name": n, "size": s, "delta": d} for n, s, d in layout(senses)],
    }
    enc = delta_encode(frames, senses)
    body = ",\n".join(json.dumps(r, separators=(",", ":")) for r in enc)
    return json.dumps(head, separators=(",", ":"))[:-1] + ',"frames":[\n' + body + "\n]}\n"
