"""Checks on the senses that scenarios share (walk_2m, hose_leak): what the body senses against what the floor says.
They read the record of the senses (emu/senserec.py): a row for each step of the floor (5 ms) and one for each frame."""
import math

from scenario import bad, check, ok, skip
from scenarios.walking import walk_window

MIN_HOLD_S = 0.025         # a touch that lasts less than one sample of the feet is not an event
AGREE_S = 0.050             # the sensed touch follows a touchdown or a lift-off of the floor within this
COP_STAND_MM = 15.0
COP_WALK_MM = 30.0
ATTITUDE_DEG = 1.0
ATTITUDE_FROM_S = 0.1       # the first readings of the inertial sensor are not judged
FULL_LOAD = 0.99            # the centre of pressure is judged while the floor carries this much of the weight


def transitions(ticks, col, leg):
    """[(t_s, value)]: the changes of the touch of foot `leg` in column `col` of the rows of the floor's steps. A change
    that is undone within MIN_HOLD_S (the floor's touch flickers for a step or two when a foot just grazes it) is not one:
    a sensor that samples every 25 ms cannot see it."""
    out, prev, since, seen = [], None, None, None   # `seen` is the value held since `since`
    for row in ticks:
        v, t = row[col] >> leg & 1, row[0] / 1e6
        if v != seen:
            seen, since = v, t
        elif seen != prev and t - since >= MIN_HOLD_S:
            if prev is not None:
                out.append((since, seen))
            prev = seen
    return out


def touch_agreement(ticks, t0, t1, legs=range(8)):
    """(worst lag in s, number of changes, first problem or None): every change of the touch of the floor between t0
    and t1 has a change of the same kind of the sensed touch within AGREE_S of it, and every sensed one has one of the floor."""
    rows = [x for x in ticks if t0 * 1e6 <= x[0] <= t1 * 1e6]
    worst, n, problem = 0.0, 0, None
    for leg in legs:
        true_t, sensed_t = transitions(rows, 1, leg), transitions(rows, 2, leg)
        for t, v in true_t:
            n += 1
            near = [abs(ts - t) for ts, sv in sensed_t if sv == v and abs(ts - t) <= 1.0]
            if not near:
                problem = problem or (t, "foot %d: no sensed %s after the floor's at %.3f s" % (leg, "touchdown" if v else "lift-off", t))
                continue
            worst = max(worst, min(near))
            if min(near) > AGREE_S + 1e-9:
                problem = problem or (t, "foot %d: the sensed %s is %.0f ms from the floor's at %.3f s" % (leg, "touchdown" if v else "lift-off", min(near) * 1e3, t))
        for ts, v in sensed_t:
            if not [t for t, tv in true_t if tv == v and abs(ts - t) <= AGREE_S + 1e-9]:
                problem = problem or (ts, "foot %d: a sensed %s at %.3f s with none of the floor's near it" % (leg, "touchdown" if v else "lift-off", ts))
    return worst, n, problem


@check("touch-sensed", "feet", "The sensed touch follows every touchdown and lift-off of the floor within 50 ms")
def touch_sensed(r):
    t0, t1 = r.first_time("standing"), walk_window(r)[1]   # standing up and sitting down are not judged: the floor then calls "touch" a foot that bears nothing
    if t0 is None or t1 is None:
        return skip("the body never stood and walked")
    worst, n, problem = touch_agreement(r.sense.ticks, t0, t1)
    if problem:
        return bad("%d changes of the touch of the floor from %.2f to %.2f s; %s" % (n, t0, t1, problem[1]), t=problem[0])
    return ok("%d changes of the touch of the floor from %.2f to %.2f s, the sensed touch follows each within %.0f ms at most (asked: %.0f ms)"
              % (n, t0, t1, worst * 1e3, AGREE_S * 1e3)) if n else skip("the floor's touch never changes between %.2f and %.2f s" % (t0, t1))


@check("cop-sensed", "stability", "The sensed centre of pressure is within 15 mm of the floor's standing, 30 mm walking")
def cop_sensed(r):
    stand, move, invalid, n_walk = [], [], 0, 0
    for f in r.sense.frames:
        t = f["t_us"] / 1e6
        if t < 1.0 or f["force"] < FULL_LOAD * f["weight"] or f["floor_cop"] is None:
            continue
        walking = f["state"] == "walking"
        n_walk += walking
        if f["cop"] is None:
            invalid += walking
            continue
        err = (t, math.hypot(f["cop"][0] - f["floor_cop"][0], f["cop"][1] - f["floor_cop"][1]))
        if f["state"] == "standing" and all(f["floor_touch"]):
            stand.append(err)
        elif walking:
            move.append(err)
    if not stand or not move:
        return skip("the body did not both stand and walk with the floor carrying its weight")
    ws, wm = max(stand, key=lambda x: x[1]), max(move, key=lambda x: x[1])
    detail = ("standing: %d frames, worst %.1f mm (asked %.0f); walking: %d frames, worst %.1f mm (asked %.0f), "
              "valid in all but %d of %d frames" % (len(stand), ws[1], COP_STAND_MM, len(move), wm[1], COP_WALK_MM, invalid, n_walk))
    good = ws[1] <= COP_STAND_MM and wm[1] <= COP_WALK_MM and invalid <= 0.05 * n_walk
    return (ok if good else bad)(detail, t=(ws if ws[1] > COP_STAND_MM else wm)[0])


@check("attitude-sensed", "body", "Roll and pitch as sensed are within 1 degree of the floor's")
def attitude_sensed(r):
    rows = [x for x in r.sense.ticks if x[0] >= ATTITUDE_FROM_S * 1e6]
    worst = max(rows, key=lambda x: max(abs(x[4] - x[6]), abs(x[5] - x[7])))
    err = math.degrees(max(abs(worst[4] - worst[6]), abs(worst[5] - worst[7])))
    return (ok if err <= ATTITUDE_DEG else bad)("worst error of roll and pitch %.3f degrees at %.3f s (asked: %.1f)"
                                                % (err, worst[0] / 1e6, ATTITUDE_DEG), t=worst[0] / 1e6)
