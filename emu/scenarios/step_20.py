"""step_20: the body walks straight up a step of 20 mm, with the gait as it is (no reflex for the ground).
What is counted: the feet that touch the step early, the ones that meet its face, the tilt, the margin, the scrub, the speed
(scenarios/uneven.py)."""
import ground
from scenarios import uneven
from scenarios.uneven import CHECKS  # noqa: F401  (the scenario's list)

NAME = "step_20"
DESCRIPTION = "the body walks straight up a step of 20 mm, with no reflex for the ground: what goes wrong is counted"
GROUND = ground.Ground([ground.Step(x=300.0, height=20.0)])
DISTANCE_M = 0.8
LIMIT_S = 40.0


def script(sim):
    uneven.walk(sim, DISTANCE_M, LIMIT_S)
