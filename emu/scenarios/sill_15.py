"""sill_15: the body walks straight across a sill 15 mm high, 30 mm wide, with the gait as it is (no reflex for the ground).
What is counted: the feet that touch the sill early, the ones that cross its faces, the tilt, the margin, the scrub, the speed
(scenarios/uneven.py)."""
import ground
from scenarios import uneven
from scenarios.uneven import CHECKS  # noqa: F401  (the scenario's list)

NAME = "sill_15"
DESCRIPTION = "the body walks straight across a sill of 15 mm, with no reflex for the ground: what goes wrong is counted"
GROUND = ground.Ground([ground.Sill(x=300.0, width=30.0, height=15.0)])
DISTANCE_M = 0.8
LIMIT_S = 40.0


def script(sim):
    uneven.walk(sim, DISTANCE_M, LIMIT_S)
