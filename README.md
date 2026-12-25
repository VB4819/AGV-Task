# AGV Pathfinding

This repository contains two small examples of grid-based path planning for
automated guided vehicles (AGVs). Both planners use four-direction movement:
up, down, left, and right. Diagonal movement is not allowed.

## Requirements

- Python 3.8 or newer
- No third-party packages

Run commands from the repository directory.

## Programs

### `AGVtask11.py` - A* pathfinding

Finds a shortest path for one AGV through a rectangular grid. In the example
map, `1` marks a free cell and `0` marks an obstacle. The start and destination
are given as `(row, column)` coordinates. The script prints the path and its
number of steps, or reports when no path exists.

```console
python AGVtask11.py
```

### `AGVtask12.py` — Conflict-Based Search

Plans paths for multiple AGVs. It uses Conflict-Based Search (CBS), with A*
search for each agent's individual path. Agents may wait in a cell; the planner
avoids both shared-cell conflicts and head-on edge swaps. An AGV remains at its
destination after arriving.

The example defines a 10-by-10 grid, three obstacle cells, and two agents.
Paths are printed as `(row, column)` coordinates along with their step counts.
The default finite planning horizon is
`grid width * grid height * max(1, number of agents)`. The returned plan
minimizes the sum of path lengths among plans found within that horizon; if no
plan is found within it, the script reports that.

```console
python AGVtask12.py
```

### `pathfinding.py` - Shared grid and search functions

Provides the `Grid` model and A* search used by both programs. `Grid` accepts
obstacles as `(row, column)` pairs; its `from_matrix` constructor accepts maps
using `1` for free cells and `0` for blocked cells.

## Tests

Run the standard-library unit tests with:

```console
python -m unittest -v
```

The tests cover shortest-path behavior, unreachable destinations, and CBS
resolution of both shared-cell and edge-swap conflicts.
