import os

# Revision: IO fix only -- umask 0o022 and chmod 0o644 on the output file,
# MAKEFUN_INPUT_DIR/MAKEFUN_OUTPUT_DIR with /input and /output fallbacks.
# The search algorithm below is unchanged.

# Cell values after translation: open=0, visited-from-S=1, visited-from-E=2,
# wall (including the newline at each row end and the added border rows)=3.
TRANS = bytes(
    0 if i == 46 else 1 if i == 83 else 2 if i == 69 else 3 for i in range(256)
)
# For the bit-parallel search: open cells become '1', everything else '0'.
# A maze's bytes already have stride w+1 (the newline is the wall column),
# so int(translated reversed, 2) is a bitmask whose bit i is byte i.
CH = bytes(49 if i in (46, 83, 69) else 48 for i in range(256))
# Expand one byte of a visited bitmask into 8 cell bytes (3=visited, 0=not).
EXP = [bytes(3 if (b >> k) & 1 else 0 for k in range(8)) for b in range(256)]


def cell_bidir(g, qa, qb, stride, da=0, db=0, cap=None):
    """Bidirectional BFS on a translated grid; qa nodes are marked 1,
    qb nodes 2. Expands the smaller frontier, one level at a time.
    Returns (answer, qa, qb, da, db); answer is None if the expansion
    cap was hit first, with the state ready to resume."""
    expanded = 0
    while qa and qb:
        if cap is not None and expanded >= cap:
            return None, qa, qb, da, db
        if len(qa) <= len(qb):
            expanded += len(qa)
            da += 1
            nq = []
            ap = nq.append
            for p in qa:
                nb = p - 1
                c = g[nb]
                if not c:
                    g[nb] = 1
                    ap(nb)
                elif c == 2:
                    return da + db, qa, qb, da, db
                nb = p + 1
                c = g[nb]
                if not c:
                    g[nb] = 1
                    ap(nb)
                elif c == 2:
                    return da + db, qa, qb, da, db
                nb = p - stride
                c = g[nb]
                if not c:
                    g[nb] = 1
                    ap(nb)
                elif c == 2:
                    return da + db, qa, qb, da, db
                nb = p + stride
                c = g[nb]
                if not c:
                    g[nb] = 1
                    ap(nb)
                elif c == 2:
                    return da + db, qa, qb, da, db
            qa = nq
        else:
            expanded += len(qb)
            db += 1
            nq = []
            ap = nq.append
            for p in qb:
                nb = p - 1
                c = g[nb]
                if not c:
                    g[nb] = 2
                    ap(nb)
                elif c == 1:
                    return da + db, qa, qb, da, db
                nb = p + 1
                c = g[nb]
                if not c:
                    g[nb] = 2
                    ap(nb)
                elif c == 1:
                    return da + db, qa, qb, da, db
                nb = p - stride
                c = g[nb]
                if not c:
                    g[nb] = 2
                    ap(nb)
                elif c == 1:
                    return da + db, qa, qb, da, db
                nb = p + stride
                c = g[nb]
                if not c:
                    g[nb] = 2
                    ap(nb)
                elif c == 1:
                    return da + db, qa, qb, da, db
            qb = nq
    return -1, qa, qb, da, db


def window_open(m, stride, w, r, row, col):
    """Open cells in an 25x25 window around (row, col): a cheap guess at
    which end sits in the smaller region (a sealed room, a cup, ...), so
    a no-path maze is searched from its small side and dies quickly."""
    r0 = row - 12
    if r0 < 0:
        r0 = 0
    r1 = row + 13
    if r1 > r:
        r1 = r
    c0 = col - 12
    if c0 < 0:
        c0 = 0
    c1 = col + 13
    if c1 > w:
        c1 = w
    total = 0
    for i in range(r0, r1):
        o = i * stride
        total += m[o + c0 : o + c1].count(46)
    return total


def solve(m):
    """Shortest S->E path length in one maze (bytes, rows joined by b'\\n'),
    or -1.

    Dense or small mazes: bidirectional cell BFS.  Other mazes first get
    a bounded bidirectional cell probe (see below); if that does not
    settle the maze and the wavefront is wide, a bit-parallel BFS takes
    over, where one level is a few big-int shifts/ands over the whole
    grid, which beats per-cell work while the wavefront stays wide.  If
    the wavefront turns narrow mid-search (a corridor), switch to a cell
    BFS seeded with the current frontier, with the visited region marked
    off, so the remaining work is bounded by the unvisited cells."""
    nl = m.find(10)
    w = len(m) if nl < 0 else nl
    stride = w + 1
    r = (len(m) + 1) // stride
    s = m.find(83)
    e = m.find(69)
    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    d0 = abs(sr - er) + abs(sc - ec)
    if d0 == 1:
        return 1
    walls = m.count(35)
    if walls == 0:
        return d0
    cells = w * r
    border = b"\x03" * stride
    if cells < 1200 or walls * 5 >= cells * 2:
        g = bytearray(border + m.translate(TRANS) + border)
        return cell_bidir(g, [s + stride], [e + stride], stride)[0]

    # Probe with a bounded bidirectional cell BFS first.  If one end sits
    # in a small sealed region, its frontier dies here and the maze is
    # answered for almost nothing, which a one-ended bit search starting
    # from the wrong end would miss.  If the probe runs out of budget
    # with a narrow wavefront (a corridor), just continue it to the end;
    # with a wide wavefront, discard it and use the bit-parallel search.
    g = bytearray(border + m.translate(TRANS) + border)
    cap = cells // 25
    if cap < 800:
        cap = 800
    elif cap > 6000:
        cap = 6000
    ans, qa, qb, da, db = cell_bidir(
        g, [s + stride], [e + stride], stride, cap=cap
    )
    if ans is not None:
        return ans
    if min(len(qa), len(qb)) * 20000 <= cells:
        return cell_bidir(g, qa, qb, stride, da, db)[0]

    # Start from the end in the emptier-looking neighbourhood; on a tie
    # start from the larger index so the target bitmask stays small.
    cs = window_open(m, stride, w, r, sr, sc)
    ce = window_open(m, stride, w, r, er, ec)
    if cs < ce:
        start, target = s, e
    elif ce < cs:
        start, target = e, s
    else:
        start, target = (s, e) if s > e else (e, s)

    openi = int(m.translate(CH)[::-1], 2)
    unvis = openi ^ (1 << start)
    f = 1 << start
    tgt = 1 << target
    dist = 0
    cap = cells // 70 + 400
    check = 24
    prev_pop = 0
    while f:
        dist += 1
        f = ((f << 1) | (f >> 1) | (f << stride) | (f >> stride)) & unvis
        if f & tgt:
            return dist
        unvis ^= f
        if dist == check or dist >= cap:
            pop = f.bit_count()
            narrow = pop <= 6 if check == 24 else (
                pop * 2 < dist and pop * 2400 < cells
            )
            # A collapsing wavefront (pop falling fast) is about to reach
            # the target or die; switching then would only add overhead.
            if dist >= cap or (narrow and pop * 3 >= prev_pop):
                return switch_to_cell(m, stride, openi, unvis, f, target, dist)
            prev_pop = pop
            check *= 2
    return -1


def switch_to_cell(m, stride, openi, unvis, f, target, dist):
    """Continue a bit-parallel BFS (frontier f at distance dist, visited =
    openi ^ unvis) as a plain cell BFS from that frontier."""
    visited = openi ^ unvis
    vb = visited.to_bytes((len(m) + 7) // 8, "little")
    expanded = b"".join(EXP[b] for b in vb)[: len(m)]
    middle = (
        int.from_bytes(m.translate(TRANS), "little")
        | int.from_bytes(expanded, "little")
    ).to_bytes(len(m), "little")
    border = b"\x03" * stride
    g = bytearray(border + middle + border)
    q = []
    while f:
        lsb = f & -f
        pos = lsb.bit_length() - 1
        f ^= lsb
        g[pos + stride] = 1
        q.append(pos + stride)
    g[target + stride] = 2
    while q:
        dist += 1
        nq = []
        ap = nq.append
        for p in q:
            nb = p - 1
            c = g[nb]
            if not c:
                g[nb] = 1
                ap(nb)
            elif c == 2:
                return dist
            nb = p + 1
            c = g[nb]
            if not c:
                g[nb] = 1
                ap(nb)
            elif c == 2:
                return dist
            nb = p - stride
            c = g[nb]
            if not c:
                g[nb] = 1
                ap(nb)
            elif c == 2:
                return dist
            nb = p + stride
            c = g[nb]
            if not c:
                g[nb] = 1
                ap(nb)
            elif c == 2:
                return dist
        q = nq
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
    answers = [str(solve(m)) for m in data.split(b"\n\n")] if data else []
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, out_name)
    with open(out_path, "w") as fh:
        fh.write("\n".join(answers) + "\n")
    os.chmod(out_path, 0o644)


main()
