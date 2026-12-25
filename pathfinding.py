import heapq
from typing import Dict, Iterable, List, Optional, Set, Tuple

Coordinate = Tuple[int, int]
VertexConstraint = Tuple[int, Coordinate]
EdgeConstraint = Tuple[int, Coordinate, Coordinate]
SearchState = Tuple[Coordinate, int]


class Grid:
    def __init__(
        self,
        width: int,
        height: int,
        obstacles: Optional[Iterable[Coordinate]] = None,
    ) -> None:
        if width <= 0 or height <= 0:
            raise ValueError("Grid width and height must be positive.")
        self.width = width
        self.height = height
        self.obstacles: Set[Coordinate] = set()
        for cell in obstacles or ():
            if not self.is_valid(cell):
                raise ValueError("An obstacle is outside the grid.")
            self.obstacles.add(cell)

    @classmethod
    def from_matrix(cls, matrix: List[List[int]]) -> "Grid":
        if not matrix or not matrix[0]:
            raise ValueError("The grid matrix must not be empty.")
        width = len(matrix[0])
        if any(len(row) != width for row in matrix):
            raise ValueError("Every grid row must have the same width.")
        if any(value not in (0, 1) for row in matrix for value in row):
            raise ValueError("Grid cells must be 0 (blocked) or 1 (free).")

        obstacles = [
            (row_index, column_index)
            for row_index, row in enumerate(matrix)
            for column_index, value in enumerate(row)
            if value == 0
        ]
        return cls(width, len(matrix), obstacles)

    def is_valid(self, cell: Coordinate) -> bool:
        row, column = cell
        return 0 <= row < self.height and 0 <= column < self.width

    def is_free(self, cell: Coordinate) -> bool:
        return self.is_valid(cell) and cell not in self.obstacles

    def neighbors(self, cell: Coordinate, include_wait: bool = False) -> Iterable[Coordinate]:
        row, column = cell
        for next_cell in (
            (row - 1, column),
            (row + 1, column),
            (row, column - 1),
            (row, column + 1),
        ):
            if self.is_free(next_cell):
                yield next_cell
        if include_wait:
            yield cell


def _reconstruct_path(
    final_state: SearchState,
    parents: Dict[SearchState, Optional[SearchState]],
) -> List[Coordinate]:
    path = []
    state: Optional[SearchState] = final_state
    while state is not None:
        path.append(state[0])
        state = parents[state]
    path.reverse()
    return path


def constrained_a_star_search(
    grid: Grid,
    start: Coordinate,
    goal: Coordinate,
    vertex_constraints: Set[VertexConstraint],
    edge_constraints: Set[EdgeConstraint],
    max_time: int,
) -> Optional[List[Coordinate]]:
    if max_time < 0:
        raise ValueError("The maximum search time must not be negative.")
    if not grid.is_free(start) or not grid.is_free(goal):
        return None
    if (0, start) in vertex_constraints:
        return None

    def heuristic(cell: Coordinate) -> int:
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    start_state = (start, 0)
    parents: Dict[SearchState, Optional[SearchState]] = {start_state: None}
    visited: Set[SearchState] = set()
    open_list = [(heuristic(start), 0, start[0], start[1])]

    while open_list:
        _, time, row, column = heapq.heappop(open_list)
        cell = (row, column)
        state = (cell, time)
        if state in visited:
            continue
        visited.add(state)

        if cell == goal and not any(
            constraint_time > time and constrained_cell == goal
            for constraint_time, constrained_cell in vertex_constraints
        ):
            return _reconstruct_path(state, parents)

        if time == max_time:
            continue

        for next_cell in grid.neighbors(cell, include_wait=True):
            next_time = time + 1
            next_state = (next_cell, next_time)
            if next_state in parents:
                continue
            if (next_time, next_cell) in vertex_constraints:
                continue
            if (time, cell, next_cell) in edge_constraints:
                continue

            parents[next_state] = state
            estimate = next_time + heuristic(next_cell)
            heapq.heappush(
                open_list,
                (estimate, next_time, next_cell[0], next_cell[1]),
            )

    return None


def a_star_search(
    grid: Grid,
    start: Coordinate,
    goal: Coordinate,
) -> Optional[List[Coordinate]]:
    return constrained_a_star_search(
        grid,
        start,
        goal,
        set(),
        set(),
        grid.width * grid.height,
    )
