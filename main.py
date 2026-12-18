# 32 Road Networks entry: multi-source shortest paths per map.
# Only the reachable count and the distance sum are reported, so each
# map is solved with one Dijkstra run seeded from all of its hubs.
# Speed choices, all standard library:
#   * the whole input is parsed in one C-level map(int, split),
#   * roads are packed into single ints (target << 20 | length) in
#     per-node lists, self-loops dropped while building,
#   * heap entries are packed ints (distance << 13 | node) pushed via
#     the C _heapq module, skipping heapq.py's compile cost per run,
#   * maps whose longest road is tiny use Dial's circular buckets
#     instead of a heap, and all-zero maps degrade to plain DFS.
import os
from _heapq import heapify, heappop, heappush

INF = 1 << 62


def heap_solve(adj, hubs, n):
    """Dijkstra from every hub at once; returns (count, dist_sum)."""
    dist = [INF] * n
    heap = []
    for h in hubs:
        dist[h] = 0
        heap.append(h)
    # Packed entries sort by distance first, so hub ids alone are
    # zero-distance entries; heapify puts them in heap order.
    heapify(heap)
    count = 0
    total = 0
    push = heappush
    pop = heappop
    while heap:
        entry = pop(heap)
        d = entry >> 13
        u = entry & 8191
        if d != dist[u]:
            continue
        count += 1
        total += d
        if count == n:
            break
        for packed in adj[u]:
            v = packed >> 20
            nd = d + (packed & 1048575)
            if nd < dist[v]:
                dist[v] = nd
                push(heap, (nd << 13) | v)
    return count, total


def dial_solve(adj, hubs, n, maxw):
    """Dial's algorithm: circular buckets spanning the live window.

    Every tentative distance lies within maxw of the smallest unsettled
    one, so maxw + 1 buckets in a ring are enough.
    """
    width = maxw + 1
    buckets = [[] for _ in range(width)]
    dist = [INF] * n
    for h in hubs:
        dist[h] = 0
        buckets[0].append(h)
    queued = len(hubs)
    count = 0
    total = 0
    d = 0
    while queued:
        bucket = buckets[d % width]
        if not bucket:
            d += 1
            continue
        u = bucket.pop()
        queued -= 1
        if dist[u] != d:
            continue
        count += 1
        total += d
        if count == n:
            break
        for packed in adj[u]:
            v = packed >> 20
            nd = d + (packed & 1048575)
            if nd < dist[v]:
                dist[v] = nd
                buckets[nd % width].append(v)
                queued += 1
    return count, total


def zero_solve(adj, hubs, n):
    """All roads have length 0: reachability is the whole answer."""
    seen = bytearray(n)
    stack = []
    for h in hubs:
        seen[h] = 1
        stack.append(h)
    count = 0
    while stack:
        u = stack.pop()
        count += 1
        for packed in adj[u]:
            v = packed >> 20
            if not seen[v]:
                seen[v] = 1
                stack.append(v)
    return count, 0


def solve_map(nums, pos):
    """Solve one map starting at nums[pos]; return (line, next_pos)."""
    n = nums[pos]
    m = nums[pos + 1]
    s = nums[pos + 2]
    pos += 3
    hubs = nums[pos:pos + s]
    pos += s
    edge_end = pos + 3 * m
    if s == n:
        return f"{n} 0", edge_end
    if m == 0:
        return f"{s} 0", pos
    adj = [[] for _ in range(n)]
    it = iter(nums[pos:edge_end])
    for u, v, w in zip(it, it, it):
        if u != v:
            adj[u].append((v << 20) | w)
    maxw = max(nums[pos + 2:edge_end:3])
    if maxw == 0:
        count, total = zero_solve(adj, hubs, n)
    elif maxw <= 16 and n * maxw <= 131072:
        count, total = dial_solve(adj, hubs, n, maxw)
    else:
        count, total = heap_solve(adj, hubs, n)
    return f"{count} {total}", edge_end


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = [f for f in os.listdir(in_dir) if f.endswith(".in")][0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        nums = list(map(int, fh.read().split()))
    lines = []
    pos = 1
    for _ in range(nums[0]):
        line, pos = solve_map(nums, pos)
        lines.append(line)
    out_path = os.path.join(out_dir, name[:-3] + ".out")
    with open(out_path, "wb") as fh:
        fh.write(("\n".join(lines) + "\n").encode())
    os.chmod(out_path, 0o644)


main()
