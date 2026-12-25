import heapq
import itertools
from typing import Dict, FrozenSet, List, Optional, Sequence, Tuple

from pathfinding import (
    Coordinate,
    EdgeConstraint,
    Grid,
    VertexConstraint,
    constrained_a_star_search,
)

Agent = Tuple[int, Coordinate, Coordinate]
AgentConstraints = Tuple[FrozenSet[VertexConstraint], FrozenSet[EdgeConstraint]]
Constraints = Tuple[AgentConstraints, ...]


class CBS:
    def __init__(
        self,
        grid: Grid,
        agents: Sequence[Agent],
        max_time: Optional[int] = None,
    ) -> None:
        self.grid = grid
        self.agents = list(agents)
        if len({agent_id for agent_id, _, _ in self.agents}) != len(self.agents):
            raise ValueError("Agent IDs must be unique.")
        if max_time is not None and max_time < 0:
            raise ValueError("The maximum planning time must not be negative.")
        self.max_time = max_time if max_time is not None else (
            grid.width * grid.height * max(1, len(self.agents))
        )

    def find_path(self) -> Optional[Dict[int, List[Coordinate]]]:
        if len({goal for _, _, goal in self.agents}) != len(self.agents):
            return None

        constraints: Constraints = tuple(
            (frozenset(), frozenset()) for _ in self.agents
        )
        paths = []
        for _, start, goal in self.agents:
            path = constrained_a_star_search(
                self.grid,
                start,
                goal,
                set(),
                set(),
                self.max_time,
            )
            if path is None:
                return None
            paths.append(path)

        queue = []
        sequence = itertools.count()
        initial_cost = sum(len(path) - 1 for path in paths)
        heapq.heappush(queue, (initial_cost, next(sequence), constraints, paths))
        visited_constraints = {constraints}

        while queue:
            _, _, current_constraints, current_paths = heapq.heappop(queue)
            conflict = self._find_conflict(current_paths)
            if conflict is None:
                return {
                    agent_id: current_paths[index]
                    for index, (agent_id, _, _) in enumerate(self.agents)
                }

            kind, time, first_index, second_index, first, second = conflict
            if kind == "vertex":
                branches = (
                    (first_index, (time, first), None),
                    (second_index, (time, second), None),
                )
            else:
                branches = (
                    (first_index, None, (time, first[0], first[1])),
                    (second_index, None, (time, second[0], second[1])),
                )

            for agent_index, vertex_constraint, edge_constraint in branches:
                child_constraints = list(current_constraints)
                vertices, edges = child_constraints[agent_index]
                new_vertices = set(vertices)
                new_edges = set(edges)
                if vertex_constraint is not None:
                    new_vertices.add(vertex_constraint)
                if edge_constraint is not None:
                    new_edges.add(edge_constraint)
                child_constraints[agent_index] = (
                    frozenset(new_vertices),
                    frozenset(new_edges),
                )
                child_constraints_tuple = tuple(child_constraints)
                if child_constraints_tuple in visited_constraints:
                    continue
                visited_constraints.add(child_constraints_tuple)

                _, start, goal = self.agents[agent_index]
                new_path = constrained_a_star_search(
                    self.grid,
                    start,
                    goal,
                    set(new_vertices),
                    set(new_edges),
                    self.max_time,
                )
                if new_path is None:
                    continue

                child_paths = list(current_paths)
                child_paths[agent_index] = new_path
                child_cost = sum(len(path) - 1 for path in child_paths)
                heapq.heappush(
                    queue,
                    (
                        child_cost,
                        next(sequence),
                        child_constraints_tuple,
                        child_paths,
                    ),
                )

        return None

    @staticmethod
    def _position_at(path: List[Coordinate], time: int) -> Coordinate:
        return path[min(time, len(path) - 1)]

    def _find_conflict(self, paths: List[List[Coordinate]]):
        last_time = max((len(path) - 1 for path in paths), default=0)

        for time in range(last_time + 1):
            for first_index in range(len(paths)):
                first = self._position_at(paths[first_index], time)
                for second_index in range(first_index + 1, len(paths)):
                    second = self._position_at(paths[second_index], time)
                    if first == second:
                        return (
                            "vertex",
                            time,
                            first_index,
                            second_index,
                            first,
                            second,
                        )

        for time in range(last_time):
            for first_index in range(len(paths)):
                first_start = self._position_at(paths[first_index], time)
                first_end = self._position_at(paths[first_index], time + 1)
                for second_index in range(first_index + 1, len(paths)):
                    second_start = self._position_at(paths[second_index], time)
                    second_end = self._position_at(paths[second_index], time + 1)
                    if (
                        first_start != first_end
                        and first_start == second_end
                        and first_end == second_start
                    ):
                        return (
                            "edge",
                            time,
                            first_index,
                            second_index,
                            (first_start, first_end),
                            (second_start, second_end),
                        )

        return None


def main() -> None:
    grid = Grid(
        10,
        10,
        obstacles={(3, 3), (4, 3), (5, 3)},
    )
    agents = [
        (1, (1, 1), (8, 8)),
        (2, (1, 2), (8, 7)),
    ]
    cbs = CBS(grid, agents)
    paths = cbs.find_path()

    if paths is None:
        print("No conflict-free plan was found within {} time steps.".format(cbs.max_time))
        return

    total_steps = 0
    for agent_id, path in paths.items():
        steps = len(path) - 1
        total_steps += steps
        print("Agent {} ({} steps): {}".format(agent_id, steps, path))
    print("Total steps: {}".format(total_steps))


if __name__ == "__main__":
    main()
