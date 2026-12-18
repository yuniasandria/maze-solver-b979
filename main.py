import os
import sys

WALL = 35
OPEN = 46


class _Abort(Exception):
    pass


def _prep(data):
    cols = data.find(b"\n")
    if cols < 0:
        cols = len(data)
    stride = cols + 1
    rows = (len(data) + 1) // stride
    width = cols + 2
    size = width * (rows + 2)
    grid = bytearray(b"#" * size)
    for r in range(rows):
        dst = (r + 1) * width + 1
        grid[dst:dst + cols] = data[r * stride:r * stride + cols]
    si = data.find(b"S")
    ei = data.find(b"E")
    start = (si // stride + 1) * width + si % stride + 1
    goal = (ei // stride + 1) * width + ei % stride + 1
    return grid, rows, cols, width, size, start, goal, si % stride, si // stride, ei % stride, ei // stride


def _bfs_bidir(data):
    grid, rows, cols, width, size, start, goal, *_ = _prep(data)
    dist_a = [-1] * size
    dist_b = [-1] * size
    dist_a[start] = 0
    dist_b[goal] = 0
    grid[start] = 65
    grid[goal] = 66
    front_a = [start]
    front_b = [goal]
    level_a = 0
    level_b = 0
    g = grid
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            level_a += 1
            nxt = []
            push = nxt.append
            for p in front_a:
                q = p - 1
                v = g[q]
                if v == OPEN:
                    g[q] = 65
                    dist_a[q] = level_a
                    push(q)
                elif v == 66:
                    return level_a + dist_b[q]
                q = p + 1
                v = g[q]
                if v == OPEN:
                    g[q] = 65
                    dist_a[q] = level_a
                    push(q)
                elif v == 66:
                    return level_a + dist_b[q]
                q = p - width
                v = g[q]
                if v == OPEN:
                    g[q] = 65
                    dist_a[q] = level_a
                    push(q)
                elif v == 66:
                    return level_a + dist_b[q]
                q = p + width
                v = g[q]
                if v == OPEN:
                    g[q] = 65
                    dist_a[q] = level_a
                    push(q)
                elif v == 66:
                    return level_a + dist_b[q]
            front_a = nxt
        else:
            level_b += 1
            nxt = []
            push = nxt.append
            for p in front_b:
                q = p - 1
                v = g[q]
                if v == OPEN:
                    g[q] = 66
                    dist_b[q] = level_b
                    push(q)
                elif v == 65:
                    return level_b + dist_a[q]
                q = p + 1
                v = g[q]
                if v == OPEN:
                    g[q] = 66
                    dist_b[q] = level_b
                    push(q)
                elif v == 65:
                    return level_b + dist_a[q]
                q = p - width
                v = g[q]
                if v == OPEN:
                    g[q] = 66
                    dist_b[q] = level_b
                    push(q)
                elif v == 65:
                    return level_b + dist_a[q]
                q = p + width
                v = g[q]
                if v == OPEN:
                    g[q] = 66
                    dist_b[q] = level_b
                    push(q)
                elif v == 65:
                    return level_b + dist_a[q]
            front_b = nxt
    return -1


def _astar_bidir(data):
    grid, rows, cols, width, size, start, goal, sx, sy, ex, ey = _prep(data)
    h0 = abs(sx - ex) + abs(sy - ey)
    hax = [abs(x - ex) for x in range(cols)]
    hay = [abs(y - ey) for y in range(rows)]
    hbx = [abs(x - sx) for x in range(cols)]
    hby = [abs(y - sy) for y in range(rows)]
    ga = [-1] * size
    gb = [-1] * size
    ga[start] = 0
    gb[goal] = 0
    grid[start] = 65
    grid[goal] = 66
    buckets_a = [[(start << 22) | (sx << 11) | sy]]
    buckets_b = [[(goal << 22) | (ex << 11) | ey]]
    fa = h0
    fb = h0
    na = 1
    nb = 1
    best = 1 << 30
    expansions = 0
    g = grid
    while True:
        ia = fa - h0
        while ia < na and not buckets_a[ia]:
            ia += 1
            fa += 1
        ib = fb - h0
        while ib < nb and not buckets_b[ib]:
            ib += 1
            fb += 1
        if ia >= na or ib >= nb:
            return best if best < (1 << 30) else -1
        if fa + fb >= best + h0:
            return best
        expansions += 1
        if expansions > 3000 and fa + fb - 2 * h0 > 24:
            raise _Abort
        if fa <= fb:
            state = buckets_a[ia].pop()
            p = state >> 22
            if g[p] == 67:
                continue
            g[p] = 67
            px = (state >> 11) & 2047
            py = state & 2047
            ng = ga[p] + 1
            if gb[p] >= 0 and ga[p] + gb[p] < best:
                best = ga[p] + gb[p]
            q = p - 1
            v = g[q]
            if v != WALL and v != 67 and (ga[q] < 0 or ng < ga[q]):
                if v == OPEN:
                    g[q] = 65
                ga[q] = ng
                if gb[q] >= 0 and ng + gb[q] < best:
                    best = ng + gb[q]
                idx = ng + hax[px - 1] + hay[py] - h0
                while idx >= na:
                    buckets_a.append([])
                    na += 1
                buckets_a[idx].append((q << 22) | ((px - 1) << 11) | py)
            q = p + 1
            v = g[q]
            if v != WALL and v != 67 and (ga[q] < 0 or ng < ga[q]):
                if v == OPEN:
                    g[q] = 65
                ga[q] = ng
                if gb[q] >= 0 and ng + gb[q] < best:
                    best = ng + gb[q]
                idx = ng + hax[px + 1] + hay[py] - h0
                while idx >= na:
                    buckets_a.append([])
                    na += 1
                buckets_a[idx].append((q << 22) | ((px + 1) << 11) | py)
            q = p - width
            v = g[q]
            if v != WALL and v != 67 and (ga[q] < 0 or ng < ga[q]):
                if v == OPEN:
                    g[q] = 65
                ga[q] = ng
                if gb[q] >= 0 and ng + gb[q] < best:
                    best = ng + gb[q]
                idx = ng + hax[px] + hay[py - 1] - h0
                while idx >= na:
                    buckets_a.append([])
                    na += 1
                buckets_a[idx].append((q << 22) | (px << 11) | (py - 1))
            q = p + width
            v = g[q]
            if v != WALL and v != 67 and (ga[q] < 0 or ng < ga[q]):
                if v == OPEN:
                    g[q] = 65
                ga[q] = ng
                if gb[q] >= 0 and ng + gb[q] < best:
                    best = ng + gb[q]
                idx = ng + hax[px] + hay[py + 1] - h0
                while idx >= na:
                    buckets_a.append([])
                    na += 1
                buckets_a[idx].append((q << 22) | (px << 11) | (py + 1))
        else:
            state = buckets_b[ib].pop()
            p = state >> 22
            if g[p] == 68:
                continue
            g[p] = 68
            px = (state >> 11) & 2047
            py = state & 2047
            ng = gb[p] + 1
            if ga[p] >= 0 and gb[p] + ga[p] < best:
                best = gb[p] + ga[p]
            q = p - 1
            v = g[q]
            if v != WALL and v != 68 and (gb[q] < 0 or ng < gb[q]):
                if v == OPEN:
                    g[q] = 66
                gb[q] = ng
                if ga[q] >= 0 and ng + ga[q] < best:
                    best = ng + ga[q]
                idx = ng + hbx[px - 1] + hby[py] - h0
                while idx >= nb:
                    buckets_b.append([])
                    nb += 1
                buckets_b[idx].append((q << 22) | ((px - 1) << 11) | py)
            q = p + 1
            v = g[q]
            if v != WALL and v != 68 and (gb[q] < 0 or ng < gb[q]):
                if v == OPEN:
                    g[q] = 66
                gb[q] = ng
                if ga[q] >= 0 and ng + ga[q] < best:
                    best = ng + ga[q]
                idx = ng + hbx[px + 1] + hby[py] - h0
                while idx >= nb:
                    buckets_b.append([])
                    nb += 1
                buckets_b[idx].append((q << 22) | ((px + 1) << 11) | py)
            q = p - width
            v = g[q]
            if v != WALL and v != 68 and (gb[q] < 0 or ng < gb[q]):
                if v == OPEN:
                    g[q] = 66
                gb[q] = ng
                if ga[q] >= 0 and ng + ga[q] < best:
                    best = ng + ga[q]
                idx = ng + hbx[px] + hby[py - 1] - h0
                while idx >= nb:
                    buckets_b.append([])
                    nb += 1
                buckets_b[idx].append((q << 22) | (px << 11) | (py - 1))
            q = p + width
            v = g[q]
            if v != WALL and v != 68 and (gb[q] < 0 or ng < gb[q]):
                if v == OPEN:
                    g[q] = 66
                gb[q] = ng
                if ga[q] >= 0 and ng + ga[q] < best:
                    best = ng + ga[q]
                idx = ng + hbx[px] + hby[py + 1] - h0
                while idx >= nb:
                    buckets_b.append([])
                    nb += 1
                buckets_b[idx].append((q << 22) | (px << 11) | (py + 1))


def solve_one(data):
    if len(data) < 20000:
        return _bfs_bidir(data)
    wall_frac = data.count(b"#") / len(data)
    if wall_frac > 0.40:
        return _bfs_bidir(data)
    if wall_frac <= 0.15:
        try:
            return _astar_bidir(data)
        except _Abort:
            return _bfs_bidir(data)
    cols = data.find(b"\n")
    stride = cols + 1
    n = len(data)
    step = n // 250
    if step < 1:
        step = 1
    wall = 0
    wall_run = 0
    for i in range(stride + 1, n - stride - 1, step):
        if data[i] == WALL:
            wall += 1
            if data[i - 1] == WALL and data[i + 1] == WALL:
                wall_run += 1
    if wall and wall_run / wall > 0.85 and wall_frac > 0.15:
        return _bfs_bidir(data)
    try:
        return _astar_bidir(data)
    except _Abort:
        return _bfs_bidir(data)


def main():
    in_dir = sys.argv[1] if len(sys.argv) > 1 else "/input"
    out_dir = sys.argv[2] if len(sys.argv) > 2 else "/output"
    names = sorted(os.listdir(in_dir))
    name = names[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    chunks = data.rstrip(b"\n").split(b"\n\n")
    answers = [str(solve_one(chunk)) for chunk in chunks if chunk]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        fh.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
