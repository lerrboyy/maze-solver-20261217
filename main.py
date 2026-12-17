#!/usr/bin/env python3
"""Fastest Python maze shortest-path solver (make.fun entry).

Reads the single <id>.in file from /input (or MAKEFUN_INPUT_DIR), solves
every maze in it, and writes one answer per line to /output/<id>.out
(or MAKEFUN_OUTPUT_DIR). Mazes are separated by exactly one empty line.

Method: a hybrid chosen per maze from its size, free-cell density and
Manhattan distance, because no single BFS variant wins everywhere
(measured on generated open / perfect-maze / random-wall / snake /
unreachable cases up to 400k cells):

- Dense mazes with a moderate Manhattan distance use bit-parallel BFS:
  free cells are bits of one Python int (newline bits are 0, so the
  sentinel trick carries over) and one BFS level is a handful of
  C-speed big-int shifts/ands. A short queue BFS probe from E runs
  first so an enclosed E pocket is proven unreachable in milliseconds
  instead of exploring the whole grid from S. If the bitset frontier
  stays tiny for many levels (corridor topology, where per-level
  big-int cost is wasted) the bitset search aborts and the queue
  search takes over from the probe state.
- Other large mazes use bidirectional queue BFS on a sentinel-padded
  byte grid, expanding the smaller frontier. The meeting distance is
  exact because a cell first touched from the other side always sits
  in that side's current frontier, so no distance arrays are needed.
  If both frontiers stay tiny the search switches to unidirectional
  BFS, whose per-cell cost is lower.
- Small mazes use unidirectional BFS with a sentinel-terminated queue;
  1-row / 1-column mazes are answered by a single C-speed scan.

The queue searches share one representation: flat indices into a
bytearray where the newline at each row end is a wall cell and one wall
row pads top and bottom, so every neighbour index is in bounds and one
byte comparison decides wall/free -- no modulo, no row/column
bookkeeping, no tuple coordinates, no separate visited set (cells are
encoded 0 free, 1 wall, 2/3 visited-by-side).
"""

import os

# '#', '\n' -> 1 (wall); '.', 'S' -> 0 (free); 'E' -> 2 (target, uni mode)
_ENC = bytes.maketrans(b"#.\nSE", b"\x01\x00\x01\x00\x02")


def _parse(block):
    """Return (grid, stride, s, e, cols) for one maze block of bytes."""
    nl = block.find(b"\n")
    cols = len(block) if nl < 0 else nl
    stride = cols + 1
    grid = bytearray(
        (b"#" * stride + block + b"\n" + b"#" * stride).translate(_ENC)
    )
    s = block.find(b"S") + stride
    e = block.find(b"E") + stride
    return grid, stride, s, e, cols


def _uni(grid, stride, start, depth):
    """Unidirectional BFS from `start` (already marked) at `depth`.

    Target cells carry byte value 2; free cells 0; everything else is
    treated as blocked. Returns the distance to the target or -1.
    """
    queue = [start, -1]
    append = queue.append
    d = depth
    for p in queue:
        if p < 0:
            if queue[-1] < 0:
                return -1
            d += 1
            append(-1)
            continue
        q = p - 1
        c = grid[q]
        if not c:
            grid[q] = 1
            append(q)
        elif c == 2:
            return d + 1
        q = p + 1
        c = grid[q]
        if not c:
            grid[q] = 1
            append(q)
        elif c == 2:
            return d + 1
        q = p - stride
        c = grid[q]
        if not c:
            grid[q] = 1
            append(q)
        elif c == 2:
            return d + 1
        q = p + stride
        c = grid[q]
        if not c:
            grid[q] = 1
            append(q)
        elif c == 2:
            return d + 1
    return -1


def _bidir(grid, stride, s, e, fa, fb, la, lb, explored):
    """Bidirectional BFS. Side A cells are marked 2, side B cells 3,
    walls 1, free cells 0. fa/fb are the current frontiers at depths
    la/lb. Returns the shortest distance or -1."""
    while fa and fb:
        if explored > 8192 and max(len(fa), len(fb)) < 24:
            # Corridor-like: unidirectional BFS is cheaper per cell.
            # Recode A cells as walls, B cells as free, restore E as 2,
            # then continue from the A frontier at its current depth.
            table = bytes.maketrans(b"\x02\x03", b"\x01\x00")
            grid = bytearray(bytes(grid).translate(table))
            grid[e] = 2
            queue = fa + [-1]
            append = queue.append
            d = la
            for p in queue:
                if p < 0:
                    if queue[-1] < 0:
                        return -1
                    d += 1
                    append(-1)
                    continue
                q = p - 1
                c = grid[q]
                if not c:
                    grid[q] = 1
                    append(q)
                elif c == 2:
                    return d + 1
                q = p + 1
                c = grid[q]
                if not c:
                    grid[q] = 1
                    append(q)
                elif c == 2:
                    return d + 1
                q = p - stride
                c = grid[q]
                if not c:
                    grid[q] = 1
                    append(q)
                elif c == 2:
                    return d + 1
                q = p + stride
                c = grid[q]
                if not c:
                    grid[q] = 1
                    append(q)
                elif c == 2:
                    return d + 1
            return -1
        if len(fa) <= len(fb):
            explored += len(fa)
            la += 1
            nxt = []
            append = nxt.append
            for p in fa:
                q = p - 1
                c = grid[q]
                if not c:
                    grid[q] = 2
                    append(q)
                elif c == 3:
                    return la + lb
                q = p + 1
                c = grid[q]
                if not c:
                    grid[q] = 2
                    append(q)
                elif c == 3:
                    return la + lb
                q = p - stride
                c = grid[q]
                if not c:
                    grid[q] = 2
                    append(q)
                elif c == 3:
                    return la + lb
                q = p + stride
                c = grid[q]
                if not c:
                    grid[q] = 2
                    append(q)
                elif c == 3:
                    return la + lb
            fa = nxt
        else:
            explored += len(fb)
            lb += 1
            nxt = []
            append = nxt.append
            for p in fb:
                q = p - 1
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return la + lb
                q = p + 1
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return la + lb
                q = p - stride
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return la + lb
                q = p + stride
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return la + lb
            fb = nxt
    return -1


# ASCII '0' everywhere except free cells ('.', 'S', 'E') -> '1', so
# int(translated, 2) is the free-cell bitmask (power-of-two base parses
# in linear time in C). Bit for block index i is at position len-1-i.
_BITS = bytearray(b"0" * 256)
for _ch in b".SE":
    _BITS[_ch] = 49
_BITS = bytes(_BITS)


def _bitset(block, cells):
    """Bit-parallel BFS. Returns the distance, -1 if unreachable, or
    None if the frontier stays tiny for many levels (corridor-like
    topology where queue BFS is cheaper per level)."""
    nl = block.find(b"\n")
    stride = (len(block) if nl < 0 else nl) + 1
    free = int(block.translate(_BITS), 2)
    total = len(block)
    frontier = 1 << (total - 1 - block.find(b"S"))
    target = 1 << (total - 1 - block.find(b"E"))
    remaining = free ^ frontier
    thresh = cells // 8000
    if thresh < 16:
        thresh = 16
    d = 0
    low = 0
    while frontier:
        d += 1
        frontier = (
            (frontier << 1)
            | (frontier >> 1)
            | (frontier << stride)
            | (frontier >> stride)
        ) & remaining
        if frontier & target:
            return d
        remaining ^= frontier
        if d >= 64 and not d & 31:
            # A brief frontier dip is just a bottleneck or the end of
            # the reachable component; only a long low streak means
            # corridor topology. `remaining` still holding many cells
            # rules out "almost finished".
            if frontier.bit_count() < thresh and remaining.bit_count() > cells // 8:
                low += 1
                if low >= 6:
                    return None
            else:
                low = 0
    return -1


def solve(block):
    """Shortest path length in moves for one maze block, or -1."""
    nl = block.find(b"\n")
    cols = len(block) if nl < 0 else nl
    stride = cols + 1
    rows = (len(block) + 1) // stride
    cells = rows * cols
    if rows == 1 or cols == 1:
        # Linear maze: the path is the segment between S and E.
        s_blk = block.find(b"S")
        e_blk = block.find(b"E")
        lo, hi = (s_blk, e_blk) if s_blk < e_blk else (e_blk, s_blk)
        if b"#" in block[lo:hi]:
            return -1
        return (hi - lo) // stride if cols == 1 else hi - lo
    if cells < 625:
        grid, stride, s, e, cols = _parse(block)
        grid[s] = 1
        return _uni(grid, stride, s, 0)
    s_blk = block.find(b"S")
    e_blk = block.find(b"E")
    sr, sc = divmod(s_blk, stride)
    er, ec = divmod(e_blk, stride)
    manhattan = abs(sr - er) + abs(sc - ec)
    density = (block.count(46) + 2) / cells
    grid, stride, s, e, cols = _parse(block)
    grid[s] = 2
    grid[e] = 3
    if density >= 0.72 and 40 <= manhattan <= 1600:
        # Probe from E first: an enclosed E pocket dies here in
        # milliseconds; otherwise the probe state seeds the fallback.
        fb = [e]
        lb = 0
        explored = 0
        # Budget trades ~1 ms of probe work on dense reachable mazes
        # against proving a large enclosed E pocket unreachable
        # without a full-grid search (measured: 100x100 pocket in a
        # 632x632 grid drops from ~79 ms to ~4 ms).
        budget = min(12288, cells // 16)
        while fb and explored <= budget:
            explored += len(fb)
            lb += 1
            nxt = []
            append = nxt.append
            for p in fb:
                q = p - 1
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return lb
                q = p + 1
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return lb
                q = p - stride
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return lb
                q = p + stride
                c = grid[q]
                if not c:
                    grid[q] = 3
                    append(q)
                elif c == 2:
                    return lb
            fb = nxt
        if not fb:
            return -1
        ans = _bitset(block, cells)
        if ans is not None:
            return ans
        return _bidir(grid, stride, s, e, [s], fb, 0, lb, explored)
    return _bidir(grid, stride, s, e, [s], [e], 0, 0, 0)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    names = [n for n in os.listdir(in_dir) if n.endswith(".in")]
    if not names:
        names = os.listdir(in_dir)
    name = sorted(names)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [str(solve(block)) for block in data.split(b"\n\n") if block]
    os.makedirs(out_dir, exist_ok=True)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
