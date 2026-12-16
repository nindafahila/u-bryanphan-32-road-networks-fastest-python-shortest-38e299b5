# 32 Road Networks: Fastest Python Shortest Paths

`main.py` reads the single test file from `MAKEFUN_INPUT_DIR` (fallback
`/input`), solves each map with a multi-source Dijkstra over packed-integer
edges and packed heap entries (Dial's circular buckets when edge weights are
small, plain reachability when every road is free), and writes one
`count sum` line per map to `MAKEFUN_OUTPUT_DIR` (fallback `/output`).
