"""The ground of the first floor: not one plane but a few pieces on a plane (docs/emulation.md, "The ground").

The room frame is the one of emu/floor.py: x forward at the start, y left, z up, millimetres, the flat ground at z = 0.
Every piece is a band across the path: it is given by its place along x and is as wide as the room along y. The height
of the ground at a point is the sum of what the pieces add, so a sill may lie on a step or on a ramp.

    Sill(x, width, height)         a bar from x to x + width, `height` high, with a vertical face at each side
    Step(x, height)                the ground beyond x is `height` higher (negative: lower), with a vertical face at x
    Ramp(x, angle_deg, length)     from x the ground climbs at `angle_deg`; after `length` it stays at that height
                                   (length None: it climbs for ever). It has no face: the height has no jump there
    Carpet(x, width, stiffness, limit)   from x to x + width the ground gives under a point that carries: it sinks
                                   force / stiffness (N/mm), never more than `limit` (mm). It adds no height

Two questions are answered, and nothing else: `height(x, y)` (how high the rigid surface is) and `softness(x, y)`
(`None` where it is rigid, `(stiffness, limit)` where it is soft; `kind` says "rigid" or "soft"). The faces (the places
where the height jumps) are listed by `faces()`, for the events of the floor. The description in the units of the run
(metres, degrees) is `describe()`; `from_description` reads it back.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Sill:
    x: float
    width: float
    height: float

    def __post_init__(self):
        if not (self.width > 0 and self.height > 0):
            raise ValueError("a sill needs a width and a height above zero")

    def height_at(self, x):
        return self.height if self.x <= x < self.x + self.width else 0.0

    def faces(self):
        return (self.x, self.x + self.width)


@dataclass(frozen=True)
class Step:
    x: float
    height: float

    def __post_init__(self):
        if self.height == 0:
            raise ValueError("a step needs a height other than zero")

    def height_at(self, x):
        return self.height if x >= self.x else 0.0

    def faces(self):
        return (self.x,)


@dataclass(frozen=True)
class Ramp:
    x: float
    angle: float                  # degrees, above 0 and below 45
    length: float = None          # mm along x, None for ever

    def __post_init__(self):
        if not (0 < self.angle < 45) or (self.length is not None and not self.length > 0):
            raise ValueError("a ramp needs an angle between 0 and 45 degrees and a length above zero")

    def height_at(self, x):
        run = x - self.x
        if run <= 0:
            return 0.0
        if self.length is not None:
            run = min(run, self.length)
        return run * math.tan(math.radians(self.angle))

    def faces(self):
        return ()


@dataclass(frozen=True)
class Carpet:
    x: float
    width: float
    stiffness: float              # N/mm under one point that carries
    limit: float                  # mm: it never gives more than this

    def __post_init__(self):
        if not (self.width > 0 and self.stiffness > 0 and self.limit > 0):
            raise ValueError("a carpet needs a width, a stiffness and a limit above zero")

    def height_at(self, x):
        return 0.0

    def faces(self):
        return ()

    def covers(self, x):
        return self.x <= x < self.x + self.width

    def sink(self, force):
        """How far a point that carries `force` (N) goes down into it, mm."""
        return min(self.limit, max(0.0, force) / self.stiffness)


KINDS = {"sill": Sill, "step": Step, "ramp": Ramp, "carpet": Carpet}
_NAME = {v: k for k, v in KINDS.items()}
# the fields of a piece in a run (metres, degrees; the stiffness in N/m), in the order of the dataclass
_FIELDS = {"sill": ("x", "width", "height"), "step": ("x", "height"), "ramp": ("x", "angle", "length"),
           "carpet": ("x", "width", "stiffness", "limit")}
_LENGTHS = ("x", "width", "height", "length", "limit")   # mm in the floor, metres in a run



class Ground:
    """A list of pieces. No piece: the flat floor of z = 0, `flat` is true and the floor behaves as it always did."""

    def __init__(self, pieces=()):
        self.pieces = tuple(pieces)
        for p in self.pieces:
            if type(p) not in _NAME:
                raise ValueError("not a piece of ground: %r" % (p,))
        self.carpets = tuple(p for p in self.pieces if isinstance(p, Carpet))
        self.flat = not self.pieces
        self._faces = tuple(sorted({f for p in self.pieces for f in p.faces()}))

    def height(self, x, y=0.0):
        """Height of the rigid ground at (x, y), mm. `x` may be an array."""
        if self.flat:
            return x * 0.0 if hasattr(x, "shape") else 0.0
        if hasattr(x, "shape"):
            return sum((_vec(p, x) for p in self.pieces), x * 0.0)
        return sum(p.height_at(x) for p in self.pieces)

    def carpet_at(self, x, y=0.0):
        """The carpet under (x, y), or None."""
        for c in self.carpets:
            if c.covers(x):
                return c
        return None

    def softness(self, x, y=0.0):
        """None where the ground is rigid; (stiffness N/mm, limit mm) where it gives."""
        c = self.carpet_at(x, y)
        return None if c is None else (c.stiffness, c.limit)

    def kind(self, x, y=0.0):
        return "rigid" if self.carpet_at(x, y) is None else "soft"

    def faces(self):
        """The x of every vertical face (a place where the height jumps), in order."""
        return self._faces

    def describe(self):
        """The pieces as a run writes them: [{kind, ...}] in metres and degrees (stiffness in N/m), in the order given."""
        out = []
        for p in self.pieces:
            name = _NAME[type(p)]
            d = {"kind": name}
            for f in _FIELDS[name]:
                v = getattr(p, f)
                if v is not None:
                    d[f] = round(v / 1000.0 if f in _LENGTHS else v * 1000.0 if f == "stiffness" else v, 6)
            out.append(d)
        return out

    @classmethod
    def from_description(cls, items):
        pieces = []
        for d in items:
            name = d["kind"]
            kw = {f: (d[f] * 1000.0 if f in _LENGTHS else d[f] / 1000.0 if f == "stiffness" else d[f])
                  for f in _FIELDS[name] if f in d and d[f] is not None}
            pieces.append(KINDS[name](**kw))
        return cls(pieces)


def _vec(p, x):
    return np.array([p.height_at(float(v)) for v in x.reshape(-1)]).reshape(x.shape)
