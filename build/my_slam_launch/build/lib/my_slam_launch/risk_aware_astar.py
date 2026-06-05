import heapq
import math
from dataclasses import dataclass
from typing import Iterable, Optional


Cell = tuple[int, int]
State = tuple[int, int, int]


@dataclass(frozen=True)
class PlannerWeights:
    obstacle_proximity: float = 2.5
    turn: float = 0.35
    dynamic_risk: float = 6.0
    obstacle_influence_cells: int = 7
    dynamic_influence_cells: int = 9
    dynamic_block_radius_cells: int = 2
    occupied_threshold: int = 65
    allow_unknown: bool = False


@dataclass
class PlanResult:
    cells: list[Cell]
    total_cost: float
    path_length_m: float
    turns: int
    min_clearance_m: float


class RiskAwareAStar:
    """A* route planner extended with safety, smoothness and dynamic-risk costs."""

    _MOVES = (
        (1, 0, 1.0),
        (1, 1, math.sqrt(2.0)),
        (0, 1, 1.0),
        (-1, 1, math.sqrt(2.0)),
        (-1, 0, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (0, -1, 1.0),
        (1, -1, math.sqrt(2.0)),
    )

    def __init__(self, weights: Optional[PlannerWeights] = None) -> None:
        self.weights = weights or PlannerWeights()

    def plan(
        self,
        grid_data: Iterable[int],
        width: int,
        height: int,
        resolution: float,
        start: Cell,
        goal: Cell,
        dynamic_obstacles: Iterable[Cell] = (),
        risk_aware: bool = True,
    ) -> Optional[PlanResult]:
        data = list(grid_data)
        if len(data) != width * height or width <= 0 or height <= 0:
            raise ValueError('Occupancy grid dimensions do not match grid data')
        if not self._inside(start, width, height) or not self._inside(goal, width, height):
            return None

        static_blocked = {
            (x, y)
            for y in range(height)
            for x in range(width)
            if self._is_blocked(data[y * width + x])
        }
        dynamic_cells = {
            cell for cell in dynamic_obstacles if self._inside(cell, width, height)
        }
        obstacle_distance = self._distance_field(width, height, static_blocked)
        dynamic_distance = self._distance_field(width, height, dynamic_cells)

        blocked = set(static_blocked)
        if risk_aware:
            radius = self.weights.dynamic_block_radius_cells
            blocked.update(
                cell
                for cell, distance in dynamic_distance.items()
                if distance <= radius
            )
        blocked.discard(start)

        if goal in blocked:
            return None

        start_state = (start[0], start[1], -1)
        frontier: list[tuple[float, float, State]] = [
            (self._heuristic(start, goal) * resolution, 0.0, start_state)
        ]
        cost_so_far = {start_state: 0.0}
        parent: dict[State, Optional[State]] = {start_state: None}
        best_goal: Optional[State] = None

        while frontier:
            _, current_cost, current = heapq.heappop(frontier)
            if current_cost != cost_so_far.get(current):
                continue
            x, y, previous_direction = current
            if (x, y) == goal:
                best_goal = current
                break

            for direction, (dx, dy, step_units) in enumerate(self._MOVES):
                neighbor = (x + dx, y + dy)
                if not self._inside(neighbor, width, height) or neighbor in blocked:
                    continue
                if dx != 0 and dy != 0:
                    if (x + dx, y) in blocked or (x, y + dy) in blocked:
                        continue

                step_m = step_units * resolution
                added_cost = step_m
                if risk_aware:
                    added_cost += self._proximity_cost(
                        obstacle_distance.get(neighbor, math.inf),
                        self.weights.obstacle_influence_cells,
                        self.weights.obstacle_proximity,
                        step_m,
                    )
                    added_cost += self._proximity_cost(
                        dynamic_distance.get(neighbor, math.inf),
                        self.weights.dynamic_influence_cells,
                        self.weights.dynamic_risk,
                        step_m,
                    )
                    if previous_direction >= 0 and previous_direction != direction:
                        added_cost += self.weights.turn

                next_state = (neighbor[0], neighbor[1], direction)
                new_cost = current_cost + added_cost
                if new_cost >= cost_so_far.get(next_state, math.inf):
                    continue
                cost_so_far[next_state] = new_cost
                parent[next_state] = current
                priority = new_cost + self._heuristic(neighbor, goal) * resolution
                heapq.heappush(frontier, (priority, new_cost, next_state))

        if best_goal is None:
            return None

        path = self._reconstruct(parent, best_goal)
        path_length = sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) * resolution
            for a, b in zip(path, path[1:])
        )
        min_clearance = min(
            (obstacle_distance.get(cell, math.inf) * resolution for cell in path),
            default=math.inf,
        )
        return PlanResult(
            cells=path,
            total_cost=cost_so_far[best_goal],
            path_length_m=path_length,
            turns=self._count_turns(path),
            min_clearance_m=min_clearance,
        )

    def _is_blocked(self, value: int) -> bool:
        if value < 0:
            return not self.weights.allow_unknown
        return value >= self.weights.occupied_threshold

    @staticmethod
    def _inside(cell: Cell, width: int, height: int) -> bool:
        return 0 <= cell[0] < width and 0 <= cell[1] < height

    @staticmethod
    def _heuristic(cell: Cell, goal: Cell) -> float:
        dx = abs(goal[0] - cell[0])
        dy = abs(goal[1] - cell[1])
        return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)

    @staticmethod
    def _proximity_cost(
        distance_cells: float,
        influence_cells: int,
        weight: float,
        step_m: float,
    ) -> float:
        if influence_cells <= 0 or distance_cells >= influence_cells:
            return 0.0
        risk = (influence_cells - distance_cells) / influence_cells
        return weight * risk * step_m

    @classmethod
    def _distance_field(
        cls, width: int, height: int, seeds: Iterable[Cell]
    ) -> dict[Cell, float]:
        field: dict[Cell, float] = {}
        frontier: list[tuple[float, Cell]] = []
        for seed in seeds:
            field[seed] = 0.0
            heapq.heappush(frontier, (0.0, seed))

        while frontier:
            distance, cell = heapq.heappop(frontier)
            if distance != field.get(cell):
                continue
            x, y = cell
            for dx, dy, step in cls._MOVES:
                neighbor = (x + dx, y + dy)
                if not cls._inside(neighbor, width, height):
                    continue
                candidate = distance + step
                if candidate >= field.get(neighbor, math.inf):
                    continue
                field[neighbor] = candidate
                heapq.heappush(frontier, (candidate, neighbor))
        return field

    @staticmethod
    def _reconstruct(parent: dict[State, Optional[State]], final: State) -> list[Cell]:
        result: list[Cell] = []
        current: Optional[State] = final
        while current is not None:
            result.append((current[0], current[1]))
            current = parent[current]
        result.reverse()
        return result

    @staticmethod
    def _count_turns(path: list[Cell]) -> int:
        turns = 0
        previous: Optional[Cell] = None
        for a, b in zip(path, path[1:]):
            direction = (b[0] - a[0], b[1] - a[1])
            if previous is not None and direction != previous:
                turns += 1
            previous = direction
        return turns
