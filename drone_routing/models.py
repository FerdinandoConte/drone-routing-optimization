from dataclasses import dataclass
from typing import List, Tuple, Set

@dataclass(frozen=True)
class Point:
    x: float
    y: float
    z: float

    def to_tuple(self) -> Tuple[float, float, float]:
        return (self.x, self.y, self.z)

@dataclass
class Trip:
    cost: float
    covered_nodes: Set[int]
    path: List[int]
