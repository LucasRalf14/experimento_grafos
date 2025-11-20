import heapq, time, random, math


def gen_grid(n, weight="distance"):
    graph = {}
    for i in range(n*n):
        graph[i] = []
    def idx(x, y): return x*n + y

    for x in range(n):
        for y in range(n):
            u = idx(x,y)
            for dx,dy in [(1,0),(0,1),(-1,0),(0,-1)]:
                nx,ny = x+dx,y+dy
                if 0<=nx<n and 0<=ny<n:
                    v = idx(nx,ny)
                    if weight=="distance":
                        w = 1
                    elif weight=="time":
                        w = random.randint(1,10)
                    else:
                        w = random.randint(1,20)
                    graph[u].append((v,w))
    return graph

def manhattan(a,b,n):
    ax,ay = a//n, a%n
    bx,by = b//n, b%n
    return abs(ax-bx)+abs(ay-by)


def dijkstra(graph, start, goal):
    n = len(graph)
    dist = {i: float('inf') for i in graph}
    dist[start] = 0
    visited = set()
    pq = [(0,start)]
    expansions = 0

    while pq:
        d,u = heapq.heappop(pq)
        if u in visited: continue
        visited.add(u)
        expansions += 1
        if u == goal:
            break
        for v,w in graph[u]:
            if d + w < dist[v]:
                dist[v] = d + w
                heapq.heappush(pq, (dist[v], v))

    return dist[goal], expansions

def astar(graph, start, goal, n):
    dist = {i: float('inf') for i in graph}
    dist[start] = 0
    pq = [(0,start)]
    expansions = 0
    visited=set()

    while pq:
        _,u = heapq.heappop(pq)
        if u in visited: continue
        visited.add(u)
        expansions+=1
        if u == goal: break

        for v,w in graph[u]:
            nd = dist[u]+w
            if nd < dist[v]:
                dist[v]=nd
                f = nd + manhattan(v,goal,n)
                heapq.heappush(pq,(f,v))

    return dist[goal], expansions

def dijkstra_bidir(graph, s, t):
    front = {s:0}; back = {t:0}
    pq_f = [(0,s)]; pq_b = [(0,t)]
    visited_f=set(); visited_b=set()
    expansions=0
    best=float('inf')

    while pq_f and pq_b:
        df,u = heapq.heappop(pq_f)
        if u not in visited_f:
            visited_f.add(u)
            expansions += 1
            if u in visited_b:
                best = min(best, df + back[u])
            for v,w in graph[u]:
                nd=df+w
                if v not in front or nd < front[v]:
                    front[v]=nd
                    heapq.heappush(pq_f,(nd,v))

        db,u2 = heapq.heappop(pq_b)
        if u2 not in visited_b:
            visited_b.add(u2)
            expansions+=1
            if u2 in front:
                best = min(best, db + front[u2])
            for v,w in graph[u2]:
                nd=db+w
                if v not in back or nd < back[v]:
                    back[v]=nd
                    heapq.heappush(pq_b,(nd,v))

        if best < float('inf'):
            break

    return best, expansions

if __name__ == "__main__":
    sizes = [20, 40, 60]
    for n in sizes:
        print(f"\n--- MALHA {n}x{n} ---")
        graph = gen_grid(n, weight="time")

        s = 0
        t = n*n - 1

        for name,func in [
            ("Dijkstra", dijkstra),
            ("A*", lambda g,a,b: astar(g,a,b,n)),
            ("Dijkstra Bidirectional", dijkstra_bidir)
        ]:
            t0 = time.perf_counter()
            dist,exp = func(graph,s,t)
            t1 = time.perf_counter()
            print(f"{name:<25} | tempo={t1-t0:.4f}s | expandidos={exp}")
