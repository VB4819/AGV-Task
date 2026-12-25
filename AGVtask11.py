from pathfinding import Grid, a_star_search


def main() -> None:
    grid_map = [
        [1, 0, 1, 1, 1, 1, 0, 1, 1, 1],
        [1, 1, 1, 0, 1, 1, 1, 0, 1, 1],
        [1, 1, 1, 0, 1, 1, 0, 1, 0, 1],
        [0, 0, 1, 0, 1, 0, 0, 0, 0, 1],
        [1, 1, 1, 0, 1, 1, 1, 0, 1, 0],
        [1, 0, 1, 1, 1, 1, 0, 1, 0, 0],
        [1, 0, 0, 0, 0, 1, 0, 0, 0, 1],
        [1, 0, 1, 1, 1, 1, 0, 1, 1, 1],
        [1, 1, 1, 0, 0, 0, 1, 0, 0, 1],
    ]
    grid = Grid.from_matrix(grid_map)
    start = (8, 0)
    goal = (0, 0)

    path = a_star_search(grid, start, goal)
    if path is None:
        print("No path exists from {} to {}.".format(start, goal))
        return

    print("Shortest path ({} steps):".format(len(path) - 1))
    print(" -> ".join(str(cell) for cell in path))


if __name__ == "__main__":
    main()
