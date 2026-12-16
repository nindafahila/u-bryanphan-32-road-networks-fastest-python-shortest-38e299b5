import os
from _heapq import heapify, heappop, heappush

INF = 1 << 62


def main():
    inp = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    outd = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = ""
    for f in os.listdir(inp):
        if f.endswith(".in"):
            name = f
            break
    with open(os.path.join(inp, name), "rb") as fh:
        ints = list(map(int, fh.read().split()))

    out = []
    i = 1
    push = heappush
    pop = heappop
    for _ in range(ints[0]):
        n = ints[i]
        m = ints[i + 1]
        s = ints[i + 2]
        i += 3
        hubs = ints[i:i + s]
        i += s
        if s == n:
            i += 3 * m
            out.append(f"{n} 0")
            continue
        if m == 0:
            out.append(f"{s} 0")
            continue
        adj = [[] for _ in range(n)]
        seg = ints[i:i + 3 * m]
        i += 3 * m
        it = iter(seg)
        maxw = 0
        for u, v, w in zip(it, it, it):
            if u != v:
                adj[u].append((v << 20) | w)
                if w > maxw:
                    maxw = w
        dist = [INF] * n
        if 0 < maxw <= 64 and n * maxw <= 262144:
            width = maxw + 1
            buckets = [[] for _ in range(width)]
            for h in hubs:
                dist[h] = 0
                buckets[0].append(h)
            rem = s
            cnt = 0
            total = 0
            d = 0
            idx = 0
            while rem and cnt < n:
                b = buckets[idx]
                while b:
                    u = b.pop()
                    rem -= 1
                    if dist[u] != d:
                        continue
                    cnt += 1
                    total += d
                    for e in adj[u]:
                        v = e >> 20
                        w = e & 1048575
                        nd = d + w
                        if nd < dist[v]:
                            dist[v] = nd
                            j = idx + w
                            if j >= width:
                                j -= width
                            buckets[j].append(v)
                            rem += 1
                d += 1
                idx += 1
                if idx == width:
                    idx = 0
            out.append(f"{cnt} {total}")
            continue
        if maxw == 0:
            # Every road is free: answer is plain reachability.
            seen = bytearray(n)
            stack = []
            for h in hubs:
                if not seen[h]:
                    seen[h] = 1
                    stack.append(h)
            cnt = 0
            while stack:
                u = stack.pop()
                cnt += 1
                for e in adj[u]:
                    v = e >> 20
                    if not seen[v]:
                        seen[v] = 1
                        stack.append(v)
            out.append(f"{cnt} 0")
            continue
        heap = []
        for h in hubs:
            dist[h] = 0
            heap.append(h)
        # Packed heap entries: (distance << 13) | node, node < 8192.
        heapify(heap)
        cnt = 0
        total = 0
        while heap:
            x = pop(heap)
            u = x & 8191
            d = x >> 13
            if d != dist[u]:
                continue
            cnt += 1
            total += d
            if cnt == n:
                break
            for e in adj[u]:
                v = e >> 20
                nd = d + (e & 1048575)
                if nd < dist[v]:
                    dist[v] = nd
                    push(heap, (nd << 13) | v)
        out.append(f"{cnt} {total}")

    os.makedirs(outd, exist_ok=True)
    with open(os.path.join(outd, name[:-3] + ".out"), "w") as fh:
        fh.write("\n".join(out))
        fh.write("\n")


main()
