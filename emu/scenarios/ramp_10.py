"""ramp_10: flat ground, then a ramp of 10 degrees that the body walks up, with the gait as it is (no reflex for the ground).
What is counted: the feet that touch the ramp early, the tilt, the margin, the scrub, the speed (scenarios/uneven.py)."""
import ground
from scenarios import uneven
from scenarios.uneven import CHECKS  # noqa: F401  (the scenario's list)

NAME = "ramp_10"
DESCRIPTION = "the body walks straight up a ramp of 10 degrees, with no reflex for the ground: what goes wrong is counted"
GROUND = ground.Ground([ground.Ramp(x=300.0, angle=10.0)])
DISTANCE_M = 0.8
LIMIT_S = 40.0


def script(sim):
    uneven.walk(sim, DISTANCE_M, LIMIT_S)
