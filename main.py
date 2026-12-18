# 32 Road Networks: per map, report how many towns are reachable
# from its hubs and the sum of their shortest distances. One
# multi-source search per map answers both numbers.
# Speed choices, standard library only:
#   * parse the whole input with one C-level map(int, split),
#   * pack each road into one int (target << 20 | length),
#     dropping self-loops while the adjacency lists are built,
#   * pack heap entries as ints (distance << 13 | node) and drive
#     them through the C _heapq module directly,
#   * maps with tiny road lengths use Dial's circular buckets,
#     and all-zero maps degrade to a plain reachability walk.
import os
from _heapq import heapify, heappop, heappush

INF = 1 << 62


def dijkstra(adj, hubs, n):
    """Multi-source Dijkstra; returns (reachable, distance_sum)."""
    dist = [INF] * n
    heap = []
    for h in hubs:
        dist[h] = 0
        heap.append(h)
    # A bare hub id is a packed zero-distance entry, since packed
    # entries order by distance first; heapify arranges them.
    heapify(heap)
    reached = 0
    total = 0
    push = heappush
    pop = heappop
    while heap:
        entry = pop(heap)
        d = entry >> 13
        u = entry & 8191
        if d != dist[u]:
            continue
        reached += 1
        total += d
        if reached == n:
            break
        for packed in adj[u]:
            v = packed >> 20
            nd = d + (packed & 1048575)
            if nd < dist[v]:
                dist[v] = nd
                push(heap, (nd << 13) | v)
    return reached, total


def dial(adj, hubs, n, maxw):
    """Dial's algorithm over a ring of maxw + 1 buckets.

    Tentative distances always sit within maxw of the smallest
    unsettled distance, so the ring never wraps onto live data.
    """
    width = maxw + 1
    buckets = [[] for _ in range(width)]
    dist = [INF] * n
    for h in hubs:
        dist[h] = 0
        buckets[0].append(h)
    queued = len(hubs)
    reached = 0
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
        reached += 1
        total += d
        if reached == n:
            break
        for packed in adj[u]:
            v = packed >> 20
            nd = d + (packed & 1048575)
            if nd < dist[v]:
                dist[v] = nd
                buckets[nd % width].append(v)
                queued += 1
    return reached, total


def reachability(adj, hubs, n):
    """Every road is length 0, so counting reachable towns is all."""
    seen = bytearray(n)
    stack = []
    for h in hubs:
        seen[h] = 1
        stack.append(h)
    reached = 0
    while stack:
        u = stack.pop()
        reached += 1
        for packed in adj[u]:
            v = packed >> 20
            if not seen[v]:
                seen[v] = 1
                stack.append(v)
    return reached, 0


def solve_map(nums, pos):
    """Solve the map at nums[pos]; return (output_line, next_pos)."""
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
    triples = iter(nums[pos:edge_end])
    for u, v, w in zip(triples, triples, triples):
        if u != v:
            adj[u].append((v << 20) | w)
    maxw = max(nums[pos + 2:edge_end:3])
    if maxw == 0:
        reached, total = reachability(adj, hubs, n)
    elif maxw <= 16 and n * maxw <= 131072:
        reached, total = dial(adj, hubs, n, maxw)
    else:
        reached, total = dijkstra(adj, hubs, n)
    return f"{reached} {total}", edge_end


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = [f for f in os.listdir(in_dir) if f.endswith(".in")][0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        nums = list(map(int, fh.read().split()))
    lines = []
    append = lines.append
    pos = 1
    for _ in range(nums[0] if nums else 0):
        line, pos = solve_map(nums, pos)
        append(line)
    out_path = os.path.join(out_dir, name[:-3] + ".out")
    with open(out_path, "wb") as fh:
        fh.write(("\n".join(lines) + "\n").encode())
    os.chmod(out_path, 0o644)


main()
