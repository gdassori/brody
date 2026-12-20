"""Checks that every scenario has."""
from scenario import bad, check, ok


@check("joints-in-limits", "legs", "No joint leaves its limits")
def joints_in_limits(r):
    low = min(r.ticks, key=lambda x: x[1])
    detail = "closest to a limit: %.2f degrees, at %.3f s" % (low[1], low[0] / 1e6)
    return (ok if low[1] >= 0 else bad)(detail, t=low[0] / 1e6)


@check("no-overrun", "system", "The control loop never overruns")
def no_overrun(r):
    n = r.series("overruns")[-1]
    return (ok if n == 0 else bad)("%d overruns of the control loop" % n)
