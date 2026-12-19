import os

# Maze shortest-path solver.
# Input: one file in MAKEFUN_INPUT_DIR (fallback /input) holding mazes
# separated by a blank line.  Output: same stem with .out in
# MAKEFUN_OUTPUT_DIR (fallback /output), one distance per line.
#
# Search: bidirectional breadth-first search on a byte grid.  Cells are
# recoded as 0 = open and unreached, 1 = reached from S, 2 = reached
# from E, 3 = wall.  A wall border row above and below, plus the
# newline byte at each row end (also recoded as wall), means neighbour
# arithmetic never needs bounds checks and never wraps around an edge.
# Each step expands whichever frontier is currently smaller, which
# keeps sealed-off ends cheap: their frontier simply dies.

CODE = bytes(
    0 if byte == 46 else 1 if byte == 83 else 2 if byte == 69 else 3
    for byte in range(256)
)


def grow(grid, frontier, mine, theirs, stride):
    """Expand frontier by one level.  Returns (next_frontier, met),
    where met is True when a step lands next to the other side."""
    steps = (-1, 1, -stride, stride)
    nxt = []
    push = nxt.append
    for pos in frontier:
        for step in steps:
            nb = pos + step
            value = grid[nb]
            if value == 0:
                grid[nb] = mine
                push(nb)
            elif value == theirs:
                return nxt, True
    return nxt, False


def distance(maze):
    """Fewest moves from S to E in one maze (bytes, LF-joined rows),
    or -1 when E is unreachable."""
    first_nl = maze.find(10)
    width = len(maze) if first_nl < 0 else first_nl
    stride = width + 1
    start = maze.find(83)
    goal = maze.find(69)
    s_row, s_col = divmod(start, stride)
    g_row, g_col = divmod(goal, stride)
    manhattan = abs(s_row - g_row) + abs(s_col - g_col)
    if manhattan == 1 or 35 not in maze:
        # Adjacent cells, or a grid with no walls at all: a monotone
        # row/column walk is always available and clearly optimal.
        return manhattan
    border = b"\x03" * stride
    grid = bytearray(border + maze.translate(CODE) + border)
    front_s = [start + stride]
    front_e = [goal + stride]
    depth_s = 0
    depth_e = 0
    while front_s and front_e:
        if len(front_s) <= len(front_e):
            depth_s += 1
            front_s, met = grow(grid, front_s, 1, 2, stride)
        else:
            depth_e += 1
            front_e, met = grow(grid, front_e, 2, 1, stride)
        if met:
            return depth_s + depth_e
    return -1


def main():
    os.umask(0o022)
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [str(distance(m)) for m in data.split(b"\n\n")] if data else []
    stem = name[:-3] if name.endswith(".in") else name
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, stem + ".out")
    with open(out_path, "w") as fh:
        fh.write("\n".join(answers) + "\n")
    os.chmod(out_path, 0o644)


main()
