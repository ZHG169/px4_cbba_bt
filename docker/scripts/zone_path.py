#!/usr/bin/env python3
"""假身體繞開禁入區（itest 的 ros_bridge、demo 的 fake_nav_body 共用；2026-11-22 起，11-23 抽成模組）。
site-config/yard/zones.geojson 裡 no_entry 含這個平台的區域當成障礙（外框矩形；yard 的區域都是矩形），
用角落的可視圖＋Dijkstra 找最短路。真的狗由 Nav2 的 keepout filter 擋（swarm_events/scripts/zones_to_keepout.py 產生遮罩）。
只用標準庫。
"""
import json
import os

ZONES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "site-config", "yard", "zones.geojson")
ZONE_MARGIN = 1.0          # 離區域邊緣至少這麼遠
CORNER_MARGIN = 1.3        # 繞過角落的點（比 ZONE_MARGIN 大一點，沿著邊走不會被當成穿過）
PLATFORM_KEY = {"dog": "quadruped", "uav": "uav"}


def load_blocks(path=ZONES):
    """{平台: [(x0, x1, y0, y1)]}：每個平台不能進的區域（外框；yard 的區域都是矩形）；平台是 dog、uav"""
    try:
        with open(path, encoding="utf-8") as f:
            doc = json.load(f)
    except (OSError, ValueError):
        return {}
    out = {}
    for feat in doc.get("features", []):
        ring = feat.get("geometry", {}).get("coordinates", [[]])[0]
        if not ring:
            continue
        box = (min(p[0] for p in ring), max(p[0] for p in ring), min(p[1] for p in ring), max(p[1] for p in ring))
        for plat, key in PLATFORM_KEY.items():
            if key in feat.get("properties", {}).get("no_entry", []):
                out.setdefault(plat, []).append(box)
    return out


def _crosses(a, b, box, m):
    """線段 a→b 有沒有穿過外擴 m 的矩形內部（Liang–Barsky 裁切）"""
    x0, x1, y0, y1 = box[0] - m, box[1] + m, box[2] - m, box[3] + m
    dx, dy = b[0] - a[0], b[1] - a[1]
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, a[0] - x0), (dx, x1 - a[0]), (-dy, a[1] - y0), (dy, y1 - a[1])):
        if abs(p) < 1e-12:
            if q <= 0:
                return False
        else:
            r = q / p
            if p < 0:
                t0 = max(t0, r)
            else:
                t1 = min(t1, r)
            if t0 >= t1:
                return False
    return t1 - t0 > 1e-6


def _inside(pt, box, m):
    return box[0] - m < pt[0] < box[1] + m and box[2] - m < pt[1] < box[3] + m


def plan_path(start, goal, blocks):
    """start → goal 繞開 blocks 的最短路（角落的可視圖＋Dijkstra）；回傳要經過的點（含 goal）。
    起點或終點在某個區域「內部」（剛重設、或規劃器給錯）就不管那個區域，免得走不出來。
    在區域外的緩衝帶裡（任務點可以在邊線外 0.5 m，2026-11-23）：那一區只擋內部（緩衝 0），照樣繞——
    原本整個區域都不管，狗直線穿過高壓區（itest group 場景三）"""
    active = [b for b in blocks if not _inside(start, b, 0.0) and not _inside(goal, b, 0.0)]
    margin = [0.0 if _inside(start, b, ZONE_MARGIN) or _inside(goal, b, ZONE_MARGIN) else ZONE_MARGIN for b in active]

    def blocked(a, c):
        return any(_crosses(a, c, b, m) for b, m in zip(active, margin))
    if not blocked(start, goal):
        return [goal]
    nodes = [start, goal]
    for b in active:
        for x in (b[0] - CORNER_MARGIN, b[1] + CORNER_MARGIN):
            for y in (b[2] - CORNER_MARGIN, b[3] + CORNER_MARGIN):
                if not any(_inside((x, y), o, m) for o, m in zip(active, margin)):
                    nodes.append((x, y))
    n = len(nodes)
    dist, prev, done = [float("inf")] * n, [-1] * n, [False] * n
    dist[0] = 0.0
    for _ in range(n):
        u = min((i for i in range(n) if not done[i]), key=lambda i: dist[i], default=None)
        if u is None or dist[u] == float("inf"):
            break
        done[u] = True
        if u == 1:
            break
        for v in range(n):
            if done[v] or blocked(nodes[u], nodes[v]):
                continue
            d = dist[u] + ((nodes[u][0] - nodes[v][0]) ** 2 + (nodes[u][1] - nodes[v][1]) ** 2) ** 0.5
            if d < dist[v]:
                dist[v], prev[v] = d, u
    if prev[1] == -1:
        return [goal]       # 找不到路：照直線（不應該發生，閘道與 CBBA 不會把任務放在走不到的地方）
    path, i = [], 1
    while i != 0:
        path.append(nodes[i])
        i = prev[i]
    return path[::-1]
