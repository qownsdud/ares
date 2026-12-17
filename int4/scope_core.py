"""SCOPE (arXiv 2602.22707) 를 2D 로 옮긴 탐색 계획기. ROS 없이도 돈다 (int4/tools/scope_offline.py).

지도 → 뼈대 그래프 → 활성 노드 → 광선 탐침 · 고립 점수 → 근거리 계획기 → (근처에 없으면) 구역 순서 계획기
격자는 모두 [y, x] 순서. 좌표는 map 기준 m. 논문과 다른 점은 slam_records/E30_scope/README.md
"""
import math, time
import cv2, numpy as np
from scipy.cluster.vq import kmeans2
from scipy.sparse import coo_matrix, csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree
from skimage.morphology import skeletonize

wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
N8 = ((0, 1), (1, 0), (1, 1), (1, -1))


def look(eye, full, ox, oy, res, pose, half, rng):
    """앞 카메라가 지금 보는 칸을 eye 에 더한다 (t1_nodes.py 의 _look 과 같은 시야 · 거리. 광선만 1도 → 0.5도: 1도면 먼 곳에 구멍이 남아 탐침 깊이가 0.1 m 로 나온다)"""
    h, w = full.shape; x, y, a = pose; th = a + np.deg2rad(np.linspace(-half, half, int(4 * half) + 1)); r = np.arange(0.3, rng, 0.05)[:, None]
    gx = ((x + r * np.cos(th) - ox) / res).astype(int).clip(0, w - 1); gy = ((y + r * np.sin(th) - oy) / res).astype(int).clip(0, h - 1)
    ok = np.cumsum(full[gy, gx] >= 90, axis=0) == 0; eye[gy[ok], gx[ok]] = True


class Frame:
    """지도 한 장에서 뽑은 것들 (1초마다 새로)"""
    Z = 2          # 뼈대는 지도 칸 2 x 2 를 한 칸으로

    def __init__(s, c, grid, blocked, eye, dead, ox, oy, res, pose, bounds):
        s.c, s.grid, s.blocked, s.eye, s.ox, s.oy, s.res = c, grid, blocked, eye, ox, oy, res; s.ms = {}; t = time.perf_counter()
        h, w = grid.shape; X, Y = ox + (np.arange(w) + .5) * res, oy + (np.arange(h) + .5) * res; s.inside = ((Y > bounds[2]) & (Y < bounds[3]))[:, None] & ((X > bounds[0]) & (X < bounds[1]))[None]
        s.wall = grid >= 90; s.unk = (grid == -1) & s.inside; free = (grid >= 0) & (grid < 50); trav = (grid >= 0) & ~blocked
        _, L = cv2.connectedComponents(trav.astype(np.uint8), connectivity=4); i, j = s.ij(pose[0], pose[1]); k = int(0.6 / res); near = np.unique(L[max(0, i - k):i + k + 1, max(0, j - k):j + k + 1]); lut = np.zeros(L.max() + 1, bool); lut[near[near > 0]] = True; s.reach = lut[L]
        s.safe = s.reach & free & s.inside; s.unseen = s.safe & ~eye; s.target = s.unk | (free & s.inside & ~eye); s.edt = cv2.distanceTransform((cv2.resize(s.wall.astype(np.float32), None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA) == 0).astype(np.uint8), cv2.DIST_L2, 3) * res * 2          # 0.1 m 칸; s._lap("map", t)
        t = time.perf_counter(); s._skeleton(); s._lap("skeleton", t); t = time.perf_counter(); s._frontiers(dead); s._attach(); s._lap("frontier", t); t = time.perf_counter(); s._probe(); s._lap("probe", t); s._robot(pose)

    def _lap(s, n, t): s.ms[n] = (time.perf_counter() - t) * 1e3
    def ij(s, x, y): h, w = s.grid.shape; return np.clip(((np.asarray(y) - s.oy) / s.res).astype(int), 0, h - 1), np.clip(((np.asarray(x) - s.ox) / s.res).astype(int), 0, w - 1)
    def xy(s, i, j): return np.stack((s.ox + (np.asarray(j) + .5) * s.res, s.oy + (np.asarray(i) + .5) * s.res), -1)

    def clear(s, A, B):
        """A[n,2] → B[n,2] 사이에 벽이 없는가"""
        if not len(A): return np.zeros(0, bool)
        m = max(2, int(np.hypot(*(B - A).T).max() / s.res) + 1); k = np.linspace(0, 1, m)[:, None, None]; P = A + (B - A) * k; return ~s.wall[s.ij(P[..., 0], P[..., 1])].any(0)

    # 2) 뼈대 그래프: 갈림점 · 끝점 + 0.6 m 마다 노드, 간선 길이 = 뼈대를 따라 잰 길이
    def _skeleton(s):
        # 0.1 m 칸에서: 라이다 줄 사이의 작은 틈을 메워야 부챗살 모양의 가짜 고리가 안 생기고, 넓은 지도에서도 빠르다
        Z = s.Z; h, w = (d // Z * Z for d in s.grid.shape); pool = lambda m: cv2.resize(m[:h, :w].astype(np.float32), (w // Z, h // Z), interpolation=cv2.INTER_AREA) * Z * Z; ok = s.reach & s.inside; b = pool(s.blocked & s.inside) > Z * Z / 2 + .1; m = ((pool(ok) > .1) & ~b).astype(np.uint8)
        m = (cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((s.c["close"],) * 2, np.uint8)) > 0) & ~b; _, L, S, _ = cv2.connectedComponentsWithStats((~m).astype(np.uint8), connectivity=4); hole = S[:, 4] * (Z * s.res) ** 2 < s.c["hole"]; hole[0] = False; m |= hole[L] & ~b
        sk = skeletonize(m); I, J = np.nonzero(sk); n = len(I); s.sk = sk; s.skr = s.res * Z; s.nodes = np.zeros((0, 2)); s.G = csr_matrix((0, 0)); s.tree = None
        if not n: return
        idx = np.full((sk.shape[0] + 2, sk.shape[1] + 2), -1, np.int32); idx[I + 1, J + 1] = np.arange(n); a, b, w = [], [], []
        for di, dj in N8:
            q = idx[I + 1 + di, J + 1 + dj]; ok = q >= 0
            if di and dj: ok &= (idx[I + 1 + di, J + 1] < 0) & (idx[I + 1, J + 1 + dj] < 0)      # 모서리로 돌아갈 수 있으면 대각선은 잇지 않는다
            a.append(np.nonzero(ok)[0]); b.append(q[ok]); w.append(np.full(ok.sum(), s.skr * math.hypot(di, dj)))
        a, b, w = map(np.concatenate, (a, b, w)); P = coo_matrix((np.r_[w, w], (np.r_[a, b], np.r_[b, a])), (n, n)).tocsr(); deg = np.diff(P.indptr); seed = deg >= 3; end = deg <= 1
        keep = ~(seed[a] | seed[b]); k, lab = connected_components(coo_matrix((w[keep], (a[keep], b[keep])), (n, n)), directed=False); lab[seed] = -1; step = int(round(s.c["node_step"] / s.skr)); drop = np.zeros(n, bool); size = np.bincount(lab[lab >= 0], minlength=k)
        touch = np.zeros(k, int); m = seed[a] ^ seed[b]; np.add.at(touch, np.where(seed[a], lab[b], lab[a])[m], 1); tip = np.zeros(k, bool); tip[lab[end & ~seed]] = True
        byl = np.argsort(lab, kind="stable"); byl = byl[(lab < 0).sum():]; at = np.r_[0, np.cumsum(size)]; ptr, ind, isseed = P.indptr.tolist(), P.indices.tolist(), seed.tolist()
        for q in np.nonzero(size)[0]:
            px = byl[at[q]:at[q + 1]]
            if tip[q] and touch[q] and size[q] * s.skr < s.c["spur"]: drop[px] = True; continue
            first = px[np.argmax(deg[px] == 1)] if (deg[px] == 1).any() else next((p for p in px if any(isseed[v] for v in ind[ptr[p]:ptr[p + 1]])), px[0])
            order = [int(first)]; seen = {int(first)}; inside = set(px.tolist())
            while True:          # 갈림점을 뺀 조각은 한 줄이다 → 차례로 따라간다
                nx = [v for v in ind[ptr[order[-1]]:ptr[order[-1] + 1]] if v in inside and v not in seen]
                if not nx: break
                order.append(nx[0]); seen.add(nx[0])
            m_ = max(1, int(round(len(order) / step))) if touch[q] else max(1, int(round(len(order) / step)) + 1)
            seed_at = np.linspace(0, len(order) - 1, m_ + 1).round().astype(int) if not touch[q] else (np.linspace(0, len(order) - 1, m_ + 1).round().astype(int)[:-1] if deg[first] == 1 else np.linspace(0, len(order) - 1, m_ + 1).round().astype(int)[1:-1]); end[np.array(order)[seed_at]] = True
        J3 = np.nonzero(seed)[0]; rep = np.zeros(n, bool)
        if len(J3):          # 붙어 있는 갈림 칸은 하나로
            _, g = connected_components(P[J3][:, J3], directed=False); rep[J3[np.unique(g, return_index=True)[1]]] = True
        src = np.nonzero((rep | (end & ~seed)) & ~drop)[0]
        if not len(src): src = np.array([0])
        d, _, own = dijkstra(P, directed=False, indices=src, min_only=True, return_predecessors=True); lut = np.full(n + 1, -1); lut[src] = np.arange(len(src)); own = np.where(np.isfinite(d), own, -1); own = lut[own]
        u, v = own[a], own[b]; ok = (u != v) & (u >= 0) & (v >= 0) & ~drop[a] & ~drop[b]; u, v, L = u[ok], v[ok], (d[a] + w + d[b])[ok]; lo, hi = np.minimum(u, v), np.maximum(u, v); key = lo * len(src) + hi; o = np.lexsort((L, key)); key, f = np.unique(key[o], return_index=True); L = L[o][f]; lo, hi = key // len(src), key % len(src)
        s.nodes = np.stack((s.ox + (J[src] + .5) * s.skr, s.oy + (I[src] + .5) * s.skr), 1); s.G = coo_matrix((np.r_[L, L], (np.r_[lo, hi], np.r_[hi, lo])), (len(src),) * 2).tocsr(); s.edges = np.stack((lo, hi), 1); s.tree = cKDTree(s.nodes)

    # 1) frontier = 라이다 (빈칸 옆 모르는 칸) + 카메라 (안 본 빈칸의 가장자리)
    def _frontiers(s, dead):
        r2 = s.res ** 2; cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3)); grow = lambda m: cv2.dilate(m.astype(np.uint8), cross) > 0; cells, lab, kind = [], [], []; n0 = 0
        lid = s.safe & grow(s.grid == -1); Z = 4; small = cv2.resize(s.unk.astype(np.float32), None, fx=1 / Z, fy=1 / Z, interpolation=cv2.INTER_AREA); unk2 = cv2.boxFilter(small, -1, (int(4.0 / s.res / Z) + 1,) * 2, normalize=False, borderType=cv2.BORDER_CONSTANT) * r2 * Z * Z; n, L, S, C = cv2.connectedComponentsWithStats(lid.astype(np.uint8), connectivity=8)
        most = np.zeros(n, np.float32); li, lj = np.nonzero(lid); np.maximum.at(most, L[li, lj], unk2[(li // Z).clip(0, unk2.shape[0] - 1), (lj // Z).clip(0, unk2.shape[1] - 1)]); good = (S[:, 4] >= s.c["lidar_min_cells"]) & (most >= s.c["lidar_min_unknown"]); good[0] = False
        A = np.argwhere(good[L] & ~dead); cells.append(A); lab.append(L[A[:, 0], A[:, 1]]); kind.append(np.zeros(len(A), int)); n0 = n
        n, L, S, C = cv2.connectedComponentsWithStats(s.unseen.astype(np.uint8), connectivity=8); big = S[:, 4] * r2 >= s.c["cam_min_area"]; big[0] = False; U = big[L]; edge = U & grow(s.safe & s.eye); has = np.zeros(n, bool); has[np.unique(L[edge])] = True; edge |= U & ~has[L] & grow(~U)
        A = np.argwhere(edge & ~dead); cells.append(A); lab.append(L[A[:, 0], A[:, 1]] + n0); kind.append(np.ones(len(A), int)); s.left = float(s.unseen.sum() * r2); s.area = float(s.safe.sum() * r2)
        A, lab = np.concatenate(cells), np.concatenate(lab); s.fkind = np.concatenate(kind); s.fc = A; s.fxy = s.xy(A[:, 0], A[:, 1]) if len(A) else np.zeros((0, 2)); T = np.floor(s.fxy / s.c["cluster_tile"]).astype(int); s.fl = np.unique(np.c_[lab, T], axis=0, return_inverse=True)[1].ravel() if len(A) else np.zeros(0, int); m = s.fl.max() + 1 if len(A) else 0
        s.cen = np.zeros((m, 2))
        if m: cnt = np.bincount(s.fl); mean = np.stack([np.bincount(s.fl, s.fxy[:, q]) / cnt for q in (0, 1)], 1); o = np.lexsort((((s.fxy - mean[s.fl]) ** 2).sum(1), s.fl)); s.cen = s.fxy[o[np.unique(s.fl[o], return_index=True)[1]]]

    # 3) frontier 칸을 3 m 안에서 보이는 가장 가까운 노드에
    def _attach(s):
        n, m = len(s.nodes), len(s.cen); s.own = np.full(len(s.fxy), -1); s.M = np.zeros((n, m))
        if n and len(s.fxy):
            k = min(6, n); d, q = s.tree.query(s.fxy, k=k, distance_upper_bound=s.c["attach"]); d, q = d.reshape(-1, k), q.reshape(-1, k)
            for j in range(k):
                t = np.nonzero((s.own < 0) & np.isfinite(d[:, j]))[0]
                if len(t): ok = s.clear(s.fxy[t], s.nodes[q[t, j]]); s.own[t[ok]] = q[t[ok], j]
            ok = s.own >= 0; np.add.at(s.M, (s.own[ok], s.fl[ok]), 1)
        s.active = np.nonzero(s.M.sum(1))[0]

    # 4) 덩어리 중심에서 8방향 광선 → 안 본 깊이, 서로 만나는 수, 고립 점수
    def _probe(s):
        c, m = s.c, len(s.cen); s.siso = np.zeros(m); s.X = np.zeros((m, m)); s.rays = np.zeros((0, 4)); s.ray_of = np.zeros(0, int)
        if not m: s.node_iso = np.zeros(len(s.nodes)); return
        th = np.arange(8) * np.pi / 4; r = np.arange(0, c["d_init"] + c["d_max"], s.res); D = np.stack((np.cos(th), np.sin(th)), 1); P = s.cen[:, None, None] + D[None, :, None] * r[None, None, :, None]; i, j = s.ij(P[..., 0], P[..., 1]); T = s.target[i, j]; W = np.maximum.accumulate(s.wall[i, j], 2); T &= ~W
        init = r < c["d_init"]; hit = (T & init).any(2); a = (T & init).argmax(2); after = np.arange(len(r)) >= a[..., None]; stop = after & (~T | (np.arange(len(r)) >= a[..., None] + int(c["d_max"] / s.res))); b = np.where(stop.any(2), stop.argmax(2), len(r) - 1); dep = (b - a) * s.res * hit
        s.depth = dep.sum(1) / np.maximum(1, hit.sum(1)); k, q = np.nonzero(hit); A = s.cen[k] + D[q] * r[a[k, q]][:, None]; B = s.cen[k] + D[q] * r[b[k, q]][:, None]; s.rays = np.c_[A, B]; s.ray_of = k
        if len(k):
            cr = lambda u, v: u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]; lo, hi = np.minimum(A, B), np.maximum(A, B); I, J = np.nonzero(np.triu((lo[:, None, 0] <= hi[None, :, 0]) & (lo[None, :, 0] <= hi[:, None, 0]) & (lo[:, None, 1] <= hi[None, :, 1]) & (lo[None, :, 1] <= hi[:, None, 1]) & (k[:, None] != k[None]))); d = B - A; far = lambda p, q: cr(d[p], A[q] - A[p]) * cr(d[p], B[q] - A[p]) < 0; H = far(I, J) & far(J, I); I, J = k[I[H]], k[J[H]]; np.add.at(s.X, (I, J), 1); np.add.at(s.X, (J, I), 1)
        s.siso = 1 / (1 + c["alpha"] * s.X.sum(1) + c["beta"] * s.depth); t = s.M.sum(1); s.node_iso = (s.M @ s.siso) / np.maximum(t, 1)

    def _robot(s, pose):
        """로봇을 그래프에 붙여 (가까운 노드 몇 개에 잇고) 거리 · 홉을 잰다"""
        n = len(s.nodes); s.dist = np.full(n, np.inf); s.hop = np.full(n, np.inf); s.pred = np.full(n + 1, -9999)
        if not n: return
        p = np.array(pose[:2]); k = min(12, n); d, q = s.tree.query(p, k=k); d, q = np.atleast_1d(d), np.atleast_1d(q); ok = s.clear(np.repeat(p[None], k, 0), s.nodes[q]) & (d < s.c["start_radius"]); pick = np.nonzero(ok)[0][:s.c["start_nodes"]]; pick = pick if len(pick) else np.array([0]); u, e = q[pick], np.maximum(d[pick], 1e-3); C = s.G.tocoo()
        g = coo_matrix((np.r_[C.data, e, e], (np.r_[C.row, np.full(len(u), n), u], np.r_[C.col, u, np.full(len(u), n)])), (n + 1, n + 1)).tocsr(); d, pr = dijkstra(g, indices=n, return_predecessors=True); s.dist, s.pred = d[:n], pr; s.hop = dijkstra(g, indices=n, unweighted=True)[:n] - 1

    def route(s, v):
        out = [int(v)]
        while s.pred[out[-1]] >= 0 and s.pred[out[-1]] != len(s.nodes): out.append(int(s.pred[out[-1]]))
        return s.nodes[out[::-1]]

    def corridor(s, v, pose, end, now):
        """뼈대 길 둘레만 True. A* 를 이 안에서만 돌려 모르는 곳으로 질러가거나 먼 길을 다 뒤지지 않게 한다"""
        P = np.vstack((pose[:2], s.route(v), end)); shape, ox, oy = now; q = np.round((P - (ox, oy)) / s.res).astype(np.int32); m = np.zeros(shape, np.uint8); cv2.polylines(m, [q[:, None]], False, 1, int(2 * s.c["corridor"] / s.res)); return m > 0

    def viewpoint(s, v, pose):
        """노드 둘레 0.8 m 안에서 안 본 칸이 가장 많이 들어오는 자리와 방향 → (x, y, yaw, 넓이 m2) 또는 None"""
        c = s.c; R = c["view_radius"]; a = np.arange(8) * np.pi / 4; off = np.r_[[[0, 0]], np.c_[np.cos(a), np.sin(a)] * R / 2, np.c_[np.cos(a), np.sin(a)] * R]; Q = s.nodes[v] + off; i, j = s.ij(Q[:, 0], Q[:, 1]); ok = s.reach[i, j] & s.inside[i, j] & s.clear(np.repeat(s.nodes[v][None], len(Q), 0), Q)
        roomy = ok & (s.edt[np.minimum(i // 2, s.edt.shape[0] - 1), np.minimum(j // 2, s.edt.shape[1] - 1)] > 0.4); ok = roomy if roomy.any() else ok; Q = Q[ok]
        if not len(Q): return None
        n = 72; dth = 2 * np.pi / n; th = np.arange(n) * dth; st = 0.1; r = np.arange(0.3, c["cam_range"], st); P = Q[:, None, None] + np.stack((np.cos(th), np.sin(th)), 1)[None, :, None] * r[None, None, :, None]; i, j = s.ij(P[..., 0], P[..., 1]); see = ~np.maximum.accumulate(s.wall[i, j], 2); g = ((s.target[i, j] & see) * r).sum(2) * st * dth
        k = int(math.radians(c["half_fov"]) / dth); g = sum(np.roll(g, q, 1) for q in range(-k, k + 1)); best = g.max(); near = np.hypot(*(Q - np.array(pose[:2])).T)[:, None]; q, t = np.unravel_index((g - 0.02 * near * (g > 0.9 * best)).argmax(), g.shape); return float(Q[q, 0]), float(Q[q, 1]), float(wrap(th[t])), float(g[q, t])

    # 6) 구역: 가깝고 광선을 2개 이상 같이 쓰는 활성 노드끼리 Union-Find, 큰 구역은 K-means
    def regions(s):
        V = s.active; n = len(V); s.region = np.full(len(s.nodes), -1); s.order = []
        if not n: return
        D = dijkstra(s.G, indices=V)[:, V]; M = (s.M[V] > 0).astype(float); C = M @ s.X @ M.T + (M @ M.T > 0) * s.c["n_thr"]; up = list(range(n))
        def root(a):
            while up[a] != a: up[a] = up[up[a]]; a = up[a]
            return a
        for a, b in np.argwhere(np.triu((D < s.c["d_prox"]) & (C >= s.c["n_thr"]), 1)): up[root(a)] = root(b)
        lab = np.array([root(a) for a in range(n)]); out = []
        for r in np.unique(lab):
            q = np.nonzero(lab == r)[0]; k = math.ceil(len(q) / s.c["region_size"])
            if k > 1: z = kmeans2(s.nodes[V[q]], k, minit="++", seed=1)[1]; out += [q[z == e] for e in range(k) if (z == e).any()]
            else: out.append(q)
        for e, q in enumerate(out): s.region[V[q]] = e
        # 출발점 고정, 열린 경로 TSP: 최근접 이웃 + 2-opt. 0번 = 로봇
        m = len(out); W = np.zeros((m + 1, m + 1)); dr = np.where(np.isfinite(s.dist[V]), s.dist[V], 1e3); D = np.where(np.isfinite(D), D, 1e3)
        for a in range(m):
            W[0, a + 1] = W[a + 1, 0] = dr[out[a]].min()
            for b in range(a): W[a + 1, b + 1] = W[b + 1, a + 1] = D[np.ix_(out[a], out[b])].min()
        path, rest = [0], set(range(1, m + 1))
        while rest: q = min(rest, key=lambda e: W[path[-1], e]); path.append(q); rest.remove(q)
        better = True
        while better:
            better = False
            for a in range(1, m):
                for b in range(a + 1, m + 1):
                    old = W[path[a - 1], path[a]] + (W[path[b], path[b + 1]] if b < m else 0); new = W[path[a - 1], path[b]] + (W[path[a], path[b + 1]] if b < m else 0)
                    if new < old - 1e-6: path[a:b + 1] = path[a:b + 1][::-1]; better = True
        s.order = [e - 1 for e in path[1:]]


class ScopePlanner:
    """목표 고르기 + 목표 고정. plan_to(x, y, 이 안에서만 찾을 자리 또는 None) → 경로 또는 None 은 밖에서 준다 (원본 A*)"""

    def __init__(s, c, log=print): s.c, s.log = c, log; s.f = None; s.goal = None; s.black = []; s.visits = None; s.again = False; s.done = False; s.big = 0.0; s.wait = 0; s.t_build = s.t_path = -9; s.path = []; s.events = []; s.ms = {}; s.n = 0

    def reset(s): s.goal = None; s.path = []; s.t_build = -9

    def _end(s, t, why):
        g = s.goal; s.log(f"[SCOPE #{s.n:03d}] 끝: {why} ({t - g['t']:.1f}초)"); s.events.append((t, s.n, "end", why, *g["view"][:3], g["kind"])); s.goal = None; s.path = []

    def status(s, origin):
        """탐색 끝 이유 (E46). origin = 전체 지도 (원점 x, 원점 y, 칸 크기).
        다 봄 = 남은 활성 노드 0 · 블랙리스트 0 · 포기 칸 0 · 안 본 곳 retry_unseen (5 m2) 이하, 그 밖은 포기 포함 끝. 포기한 곳 = 블랙리스트 + 포기 칸 덩어리 가운데"""
        ox, oy, res = origin; f = s.f; dead = (s.visits >= s.c["visit_max"]) if s.visits is not None else np.zeros((1, 1), bool)
        spots = [[round(float(x), 2), round(float(y), 2)] for x, y in s.black]
        if dead.any():
            n, _, _, C = cv2.connectedComponentsWithStats(dead.astype(np.uint8), connectivity=8); spots += [[round(float(ox + (cx + .5) * res), 2), round(float(oy + (cy + .5) * res), 2)] for cx, cy in C[1:n]]
        active = len(f.active) if f is not None else 0; left = float(f.left) if f is not None else 0.0; dead_m2 = float(dead.sum() * res * res)
        seen = active == 0 and not s.black and dead_m2 == 0 and left <= s.c["retry_unseen"]
        return dict(reason="all_seen" if seen else "gave_up", left_m2=round(left, 1), area_m2=round(float(f.area) if f is not None else 0.0, 1), active_n=active,
                    blacklist_n=len(s.black), dead_m2=round(dead_m2, 2), dead_cells=int(dead.sum()), retry_used=bool(s.again), spots=spots)

    def _give_up(s, full, xy):          # 가서 봤는데 (또는 볼 자리가 없는데) 남은 frontier 칸에 한 번씩 더한다
        ox, oy, res = full
        if len(xy): m = np.zeros(s.visits.shape, np.uint8); m[((xy[:, 1] - oy) / res).astype(int), ((xy[:, 0] - ox) / res).astype(int)] = 1; s.visits += cv2.dilate(m, np.ones((5, 5), np.uint8))

    def tick(s, t, pose, layers, eye_full, origin, req, plan_to):
        """→ (상태, 경로 또는 None).  origin = 전체 지도의 (원점 x, 원점 y, 칸 크기). 상태: ACTIVE, TURN_L, TURN_R, HOLD, SCAN, DONE"""
        c = s.c; grid, blocked, ox, oy, res, bounds = layers; s.now = (grid.shape, ox, oy); s.ms = {}; t0 = time.perf_counter()
        if s.visits is None: s.visits = np.zeros(eye_full.shape, np.uint8)
        if s.goal and s.goal["phase"] != "go": return s.turn(t, pose)
        if s.goal and math.dist(pose[:2], s.goal["view"][:2]) < c["arrive"]: s.goal.update(phase="turn", t1=t); return s.turn(t, pose)
        if s.f is None or t - s.t_build >= c["rebuild"] - 1e-3 or s.goal is None:
            h, w = grid.shape; i, j = round((oy - origin[1]) / res), round((ox - origin[0]) / res); sl = (slice(i, i + h), slice(j, j + w)); s.f = Frame(c, grid, blocked, eye_full[sl], s.visits[sl] >= c["visit_max"], ox, oy, res, pose, bounds); s.t_build = t; s.f.regions(); s.ms.update(s.f.ms)
            if s.goal and not s._still_active(): s._end(t, "비활성됨")
        if s.goal and req == "blacklist": s.black.append(s.goal["view"][:2]); s._end(t, "막힘 요청")
        if s.goal and t - s.goal["t"] > c["goal_timeout"]: s.black.append(s.goal["view"][:2]); s._end(t, "시간 초과")
        if s.goal and (req == "replan" or t - s.t_path >= c["replan"]):
            s.t_path = t; a = time.perf_counter(); p = s._path(pose, s.goal["node"], s.goal["view"], plan_to); s.ms["astar"] = (time.perf_counter() - a) * 1e3
            if p is None: s.black.append(s.goal["view"][:2]); s._end(t, "길 없음")
            else: s.path = p
        if s.goal is None: s._choose(t, pose, plan_to, origin)
        s.ms["total"] = (time.perf_counter() - t0) * 1e3; s.ms["plan"] = s.ms["total"] - s.ms.get("astar", 0)
        return ("DONE", []) if s.done and not s.goal else ("ACTIVE", s.path) if s.goal else ("SCAN", [])

    def turn(s, t, pose):
        """도착한 뒤: 시점 방향으로 돌고 1초 본다. 빨리 부를수록 (0.1초) 방향이 잘 맞는다"""
        g, c = s.goal, s.c; e = math.degrees(wrap(g["view"][2] - pose[2]))
        if g["phase"] == "turn" and (abs(e) < c["turn_tol"] or t - g["t1"] > c["turn_timeout"]): g.update(phase="look", t1=t)
        if g["phase"] == "turn": return ("TURN_L" if e > 0 else "TURN_R"), []
        if t - g["t1"] < c["look_time"]: return "HOLD", []
        g["phase"] = "seen"; s.t_build = -9; return "HOLD", []

    def after_look(s, t, origin): s._give_up(origin, s.goal["cells"]); s._end(t, "도착")

    def _still_active(s):
        f = s.f; V = f.active
        return len(V) > 0 and bool((np.hypot(*(f.nodes[V] - s.goal["node"]).T) < 0.6).any())

    def _path(s, pose, node, view, plan_to):
        """뼈대 길 둘레에서 A*. 안 되면 지도 전체에서 찾되, 뼈대 길보다 훨씬 길거나 범위 밖으로 나가면 버린다 (모르는 곳을 지나는 지름길 · 먼 길)"""
        f = s.f; V = np.nonzero(np.isfinite(f.dist))[0]
        if not len(V): return plan_to(*view[:2], None)
        v = V[np.hypot(*(f.nodes[V] - node).T).argmin()]; end = np.array(view[:2]); p = plan_to(*view[:2], f.corridor(v, pose, end, s.now))
        if p is not None: return p
        p = plan_to(*view[:2], None)
        if p is None: return None
        q = np.array(p); L = np.hypot(*np.diff(q, axis=0).T).sum(); i, j = f.ij(q[:, 0], q[:, 1]); return None if L > s.c["detour"] * (f.dist[v] + 1) + 3 or (~f.inside[i, j]).mean() * L > 1.5 else p

    def _bad(s, p): return any(math.dist(p, b) < s.c["blacklist_radius"] for b in s.black)

    def _cost(s, v, view, pose):
        c = s.c; P = np.vstack((pose[:2], s.f.route(v), view[:2])).astype(np.float32); L = np.hypot(*np.diff(P, axis=0).T).sum(); P = cv2.approxPolyDP(P[:, None], 0.25, False)[:, 0]; d = np.diff(P, axis=0); d = d[np.hypot(*d.T) > 1e-3]
        if not len(d): return abs(wrap(view[2] - pose[2])) / c["w_max"]
        a = np.arctan2(d[:, 1], d[:, 0]); return L / c["v_max"] + (abs(wrap(a[0] - pose[2])) + np.abs(wrap(np.diff(a))).sum() + abs(wrap(view[2] - a[-1]))) / c["w_max"]

    def _choose(s, t, pose, plan_to, origin):
        c, f = s.c, s.f; V = [v for v in f.active if np.isfinite(f.dist[v]) and not s._bad(f.nodes[v])]; tried = 0; s.ms.setdefault("astar", 0.0)
        C = []
        for v in V:
            if f.hop[v] > c["hops"]: continue
            w = f.viewpoint(v, pose)
            if w is None or w[3] < c["min_gain"]: s._give_up(origin, f.fxy[f.own == v]); continue
            if s._bad(w[:2]): continue
            k = s._cost(v, w, pose); iso = c["use_iso"] and f.node_iso[v] > c["iso_thr"]; C.append((k * (c["iso_factor"] if iso else 1), v, w, "근거리" + (" 고립" if iso else "")))
        C.sort(key=lambda q: q[0])
        if not C:          # 근처에 없을 때만 구역 순서로
            if c["use_region"] and f.order: far = [v for r in f.order for v in sorted((v for v in V if f.region[v] == r), key=lambda v: f.dist[v])]
            else: far = sorted(V, key=lambda v: f.dist[v])
            for v in far:
                if f.hop[v] <= c["hops"]: continue
                w = f.viewpoint(v, pose)
                if w is None or w[3] < c["min_gain"]: s._give_up(origin, f.fxy[f.own == v]); continue
                if s._bad(w[:2]): continue
                C.append((0, v, w, "구역")); 
                if len(C) >= 3: break
        for k, v, w, kind in C:
            tried += 1; a = time.perf_counter(); p = s._path(pose, f.nodes[v], w, plan_to); s.ms["astar"] += (time.perf_counter() - a) * 1e3
            if p is None and math.dist(w[:2], pose[:2]) > c["arrive"]: s.black.append(w[:2]); (s.log(f"[SCOPE] 길 없음 ({w[0]:.1f}, {w[1]:.1f})")); continue
            s.n += 1; s.goal = dict(node=f.nodes[v].copy(), view=w, t=t, phase="go", kind=kind, cells=f.fxy[f.own == v]); s.path = p or [tuple(pose[:2]), w[:2]]; s.t_path = t; s.wait = 0; s.done = False; s.events.append((t, s.n, "goal", f"{f.node_iso[v]:.2f}", *w[:3], kind)); s.log(f"[SCOPE #{s.n:03d}] {kind} ({w[0]:.2f}, {w[1]:.2f}, {math.degrees(w[2]):.0f}도) 길 {f.dist[v]:.1f} m, 새로 볼 {w[3]:.1f} m2, 고립 {f.node_iso[v]:.2f}, 활성 {len(f.active)}, 구역 {len(f.order)}"); return
        s.big = max(s.big, f.area)
        if f.area < c["min_reach"] or (f.area < 0.6 * s.big and s.wait < 40): s.wait += 1; return          # 문이 잠깐 막힌 것일 수 있다 (지금 탐색기와 같은 기준)
        if not s.again and (s.black or (s.visits >= c["visit_max"]).any()) and f.left > c["retry_unseen"]: s.again = True; s.black = []; s.visits[:] = 0; s.log(f"포기했던 곳을 한 번 더 (안 본 곳 {f.left:.1f} m2)"); return
        if not tried and not s.done and s.wait < 3: s.wait += 1; return
        if not s.done: s.done = True; s.log(f"탐색 끝: 카메라로 안 본 곳 {f.left:.1f} / {f.area:.0f} m2")


def draw(f, goal=None, path=(), pose=None, trail=(), people=(), scale=4):
    """지도 + 뼈대 + 활성 노드 (색 = S_iso: 빨강 높음 → 파랑 낮음) + 구역 순서 그림 (BGR)"""
    h, w = f.grid.shape; a = np.full((h, w, 3), 70, np.uint8); known = f.grid >= 0; a[known] = (205, 205, 205); a[known & f.eye] = (250, 250, 250); a[(f.grid >= 50) & (f.grid < 90)] = (170, 200, 220); a[f.wall] = (20, 20, 20); a[~f.inside & known & ~f.wall] = (150, 150, 150)
    if len(f.fc): a[f.fc[:, 0], f.fc[:, 1]] = np.where(f.fkind[:, None] == 0, (0, 200, 255), (255, 120, 200))
    a = cv2.resize(a, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST); P = lambda p: (int((p[0] - f.ox) / f.res * scale), int((p[1] - f.oy) / f.res * scale))  # noqa: E731
    I, J = np.nonzero(f.sk); [cv2.circle(a, (int((j + .5) * scale * f.Z), int((i + .5) * scale * f.Z)), 1, (170, 120, 40), -1) for i, j in zip(I, J)]
    for r in f.rays: cv2.line(a, P(r[:2]), P(r[2:]), (190, 230, 190), 1, cv2.LINE_AA)
    for p, q in zip(trail, trail[1:]): cv2.line(a, P(p), P(q), (60, 170, 60), 2, cv2.LINE_AA)
    for n in f.nodes: cv2.circle(a, P(n), 3, (150, 90, 20), -1, cv2.LINE_AA)
    for v in f.active: z = float(f.node_iso[v]); cv2.circle(a, P(f.nodes[v]), 7, (int(255 * (1 - z)), 60, int(255 * z)), -1, cv2.LINE_AA); cv2.circle(a, P(f.nodes[v]), 7, (0, 0, 0), 1, cv2.LINE_AA)
    for p, q in zip(path, path[1:]): cv2.line(a, P(p), P(q), (255, 100, 0), 3, cv2.LINE_AA)
    if goal is not None: g = goal["view"]; cv2.circle(a, P(g), 12, (0, 0, 255), 3, cv2.LINE_AA); cv2.arrowedLine(a, P(g), P((g[0] + math.cos(g[2]), g[1] + math.sin(g[2]))), (0, 0, 255), 3, cv2.LINE_AA)
    if pose is not None: cv2.circle(a, P(pose), 10, (0, 150, 0), -1, cv2.LINE_AA); cv2.arrowedLine(a, P(pose), P((pose[0] + .8 * math.cos(pose[2]), pose[1] + .8 * math.sin(pose[2]))), (0, 150, 0), 4, cv2.LINE_AA)
    for p in people: cv2.drawMarker(a, P(p), (200, 0, 200), cv2.MARKER_STAR, 22, 3)
    a = a[::-1].copy(); H = a.shape[0]
    for k, r in enumerate(getattr(f, "order", [])):
        m = f.nodes[f.region == r].mean(0); x, y = P(m); cv2.putText(a, str(k + 1), (x + 8, H - y - 8), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 6, cv2.LINE_AA); cv2.putText(a, str(k + 1), (x + 8, H - y - 8), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 90, 200), 2, cv2.LINE_AA)
    return a
