"""Color selection and apparent cube size at the two pickup points."""

from dataclasses import dataclass
import math


COLORS = ('red', 'blue', 'green')
DEFAULT_COLORS = ('red', 'blue')


@dataclass(frozen=True)
class Scene:
    colors: tuple = DEFAULT_COLORS
    cube_size_mm: float = 30.0
    distance_mm: float = 280.0

    def __post_init__(self):
        if (not 1 <= len(self.colors) <= 2 or not set(self.colors).issubset(COLORS)
                or len(self.colors) != len(set(self.colors))):
            raise ValueError('Choose one or two distinct colors from red, blue and green')
        if not math.isfinite(self.cube_size_mm) or self.cube_size_mm <= 0:
            raise ValueError('cube_size_mm must be finite and positive')
        if not math.isfinite(self.distance_mm) or self.distance_mm <= self.cube_size_mm:
            raise ValueError('distance_mm must be finite and larger than the cube')

    @classmethod
    def from_node(cls, node):
        return cls(tuple(node.declare_parameter('colors', list(cls.colors)).value),
                   node.declare_parameter('cube_size_mm', cls.cube_size_mm).value,
                   node.declare_parameter('distance_mm', cls.distance_mm).value)

    def area_scale(self):
        """Estimate image area for the same relative cube placement on the table."""
        reference = Scene.cube_size_mm / Scene.distance_mm
        return (self.cube_size_mm / self.distance_mm / reference) ** 2
