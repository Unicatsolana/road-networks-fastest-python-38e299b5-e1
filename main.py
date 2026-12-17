from _heapq import heappop, heappush
from _json import make_scanner
from os import _exit, listdir
from sys import argv

# Multi-source Dijkstra per map, tuned for the 0.75s cap: the whole
# input is parsed in one C pass (the _json scanner over the text with
# separators turned into commas), roads are stored as single packed
# ints (weight << 13 | head; N <= 5000 < 8192) so building adjacency
# and relaxing edges avoid tuple churn, and the frontier is a packed
# (distance << 13 | node) binary heap from _heapq, skipping the
# heapq.py compile. Maps whose heaviest road is small run Dial's
# circular buckets instead, handing the live frontier over to the
# heap if empty-bucket scans start to dominate. The answer (reachable
# count, distance sum) is accumulated as nodes settle, so no final
# pass over the distance list is needed.


class _Scan:
    object_hook = None
    parse_int = int
    parse_float = float
    parse_constant = lambda s: 0
    strict = True
    object_pairs_hook = None


def main():
    try:
        name = listdir("/input")[0]
        inp = "/input/" + name
        out = "/output/" + (name[:-3] + ".out" if name.endswith(".in")
                            else name + ".out")
    except Exception:
        # No /input mount (grade-local --driver process passes the
        # mounts as MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR env vars):
        # try those, then argv paths.
        from os import environ, makedirs
        inp = None
        env_in = environ.get("MAKEFUN_INPUT_DIR")
        if env_in:
            try:
                name = [n for n in listdir(env_in)
                        if n.endswith(".in")][0]
            except Exception:
                pass
            else:
                env_out = environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
                inp = env_in.rstrip("/") + "/" + name
                out = env_out.rstrip("/") + "/" + name[:-3] + ".out"
                makedirs(env_out, exist_ok=True)
        if inp is None:
            inp, out = argv[1], argv[2]
    with open(inp, "rb") as f:
        data = f.read()
    if len(data) < 4096:
        a = list(map(int, data.split()))
    else:
        body = data.decode().translate({32: 44, 10: 44, 9: 44, 13: 44})
        if body[-1] == ",":
            body = body[:-1]
        a = make_scanner(_Scan())("[" + body + "]", 0)[0]

    push = heappush
    pop = heappop
    inf = 1 << 62
    lines = []
    p = 1
    for _ in range(a[0]):
        n, m, s = a[p], a[p + 1], a[p + 2]
        # Dedupe hubs: a repeated hub would settle twice and inflate
        # the reachable count in both the bucket and heap paths.
        hubs = list(dict.fromkeys(a[p + 3:p + 3 + s]))
        p += 3 + s
        e = p + 3 * m
        adj = [[] for _ in range(n)]
        ws = a[p + 2:e:3]
        for u, v, w in zip(a[p:e:3], a[p + 1:e:3], ws):
            adj[u].append((w << 13) | v)
        p = e
        dist = [inf] * n
        cnt = 0
        tot = 0
        max_w = max(ws) if ws else 0
        if max_w <= 128:
            size = 1
            while size <= max_w:
                size <<= 1
            mask = size - 1
            buckets = [[] for _ in range(size)]
            for h in hubs:
                dist[h] = 0
                buckets[0].append(h)
            queued = len(hubs)
            cur = 0
            empty = 0
            heap = None
            while queued:
                bucket = buckets[cur & mask]
                if bucket:
                    while bucket:
                        u = bucket.pop()
                        queued -= 1
                        if dist[u] != cur:
                            continue
                        cnt += 1
                        tot += cur
                        for ed in adj[u]:
                            nd = cur + (ed >> 13)
                            v = ed & 8191
                            if nd < dist[v]:
                                dist[v] = nd
                                buckets[nd & mask].append(v)
                                queued += 1
                    if cnt == n:
                        break
                else:
                    empty += 1
                    if empty > 8192 and empty > cnt << 3:
                        # Distances are spread far past the bucket
                        # scan; hand the live frontier to the heap
                        # instead of scanning empty space. Settled
                        # nodes sit below cur, so a bucket entry whose
                        # distance equals its bucket's next turn is
                        # exactly the unsettled frontier.
                        heap = []
                        for idx, bk in enumerate(buckets):
                            want = cur + ((idx - cur) & mask)
                            for u in bk:
                                if dist[u] == want:
                                    heap.append((want << 13) | u)
                        heap.sort()
                        break
                cur += 1
            if heap is None:
                lines.append("%d %d" % (cnt, tot))
                continue
        else:
            heap = []
            for h in hubs:
                dist[h] = 0
                heap.append(h)
            heap.sort()
        while heap:
            ed = pop(heap)
            u = ed & 8191
            d = ed >> 13
            if d != dist[u]:
                continue
            cnt += 1
            tot += d
            if cnt == n:
                break
            for ed in adj[u]:
                nd = d + (ed >> 13)
                v = ed & 8191
                if nd < dist[v]:
                    dist[v] = nd
                    push(heap, (nd << 13) | v)
        lines.append("%d %d" % (cnt, tot))
    with open(out, "wb") as f:
        f.write(("\n".join(lines) + "\n").encode())
    _exit(0)


main()
