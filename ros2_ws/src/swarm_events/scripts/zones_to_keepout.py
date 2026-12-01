#!/usr/bin/env python3
"""site-config 的 zones.geojson → Nav2 KeepoutFilter 的遮罩（2026-11-23，docs/event_pipeline_unification.md R7、接點 ④）

同一份 zones.geojson 也是 event_manager（規劃器）檢查、移開觀察點用的；這支把「這個平台不能進」的區域（properties.no_entry
含 --platform）畫成一張 map_server 讀得懂的地圖：禁入的格子是黑（占用），其他是白（空）。Nav2 的 costmap 加 KeepoutFilter
之後，路徑不會穿過禁區（現在伯宇的 Nav2 只有 static map＋光達，沒有實體圍籬的禁區照樣會走進去）。

    python3 zones_to_keepout.py site-config/yard/zones.geojson --out keepout_yard [--platform quadruped] [--resolution 0.1] [--margin 0.3]

產生 keepout_yard.pgm、keepout_yard.yaml（map_server 用）、keepout_yard_nav2.yaml（要加進 nav2_params 的片段，給伯宇或導航組）。
座標是 site-config 的 map（ENU、公尺）；狗的 Nav2 地圖要和它同一個 map 座標系（yard 兩邊同一份世界）。只用標準庫。
"""
import argparse
import json
import math
import os


def load_zones(path, platform):
    """[(id, [(x, y), ...])]：no_entry 含 platform 的區域；最外圈的範圍 (x0, x1, y0, y1)"""
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
    zones, xs, ys = [], [], []
    for feat in doc.get("features", []):
        geom = feat.get("geometry") or {}
        if geom.get("type") != "Polygon" or not geom.get("coordinates"):
            continue
        ring = [(float(p[0]), float(p[1])) for p in geom["coordinates"][0]]
        xs += [p[0] for p in ring]
        ys += [p[1] for p in ring]
        props = feat.get("properties") or {}
        if platform in (props.get("no_entry") or []):
            zones.append((props.get("id", "?"), ring))
    if not xs:
        raise SystemExit(f"{path} 裡沒有多邊形")
    return zones, (min(xs), max(xs), min(ys), max(ys))


def inside(x, y, ring):
    c = False
    j = len(ring) - 1
    for i in range(len(ring)):
        (xi, yi), (xj, yj) = ring[i], ring[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            c = not c
        j = i
    return c


def edge_distance(x, y, ring):
    best = float("inf")
    for (ax, ay), (bx, by) in zip(ring, ring[1:] + ring[:1]):
        dx, dy = bx - ax, by - ay
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
        best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
    return best


def grid_of(map_yaml):
    """map_server 的地圖 yaml＋pgm 的格網：(解析度, 原點 x, 原點 y, 寬, 高)"""
    meta = {}
    for line in open(map_yaml, encoding="utf-8"):
        if ":" in line and not line.lstrip().startswith("#"):
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip()
    origin = [float(t) for t in meta["origin"].strip("[]").split(",")[:2]]
    image = os.path.join(os.path.dirname(map_yaml), meta["image"])
    with open(image, "rb") as f:
        tokens = []
        while len(tokens) < 3:          # P5、寬、高（略過註解）
            line = f.readline().decode("ascii", "replace")
            if not line.startswith("#"):
                tokens += line.split()
    return float(meta["resolution"]), origin[0], origin[1], int(tokens[1]), int(tokens[2])


def rasterize(zones, bounds, res, margin, pad, like=None):
    """回傳 (寬, 高, 原點 x, 原點 y, rows)：rows[0] 是最上面（y 最大）那一列，True = 禁入。
    like = (解析度, 原點 x, 原點 y, 寬, 高)：照這個格網（和 Nav2 的地圖同一個格網，禁區當 costmap 的一層時要一樣大）"""
    if like:
        res, x0, y0, w, h = like
    else:
        x0, x1, y0, y1 = bounds[0] - pad, bounds[1] + pad, bounds[2] - pad, bounds[3] + pad
        w, h = int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res))
    grid = [[False] * w for _ in range(h)]
    for _, ring in zones:
        zx0 = min(p[0] for p in ring) - margin
        zx1 = max(p[0] for p in ring) + margin
        zy0 = min(p[1] for p in ring) - margin
        zy1 = max(p[1] for p in ring) + margin
        for j in range(max(0, int((zy0 - y0) / res)), min(h, int((zy1 - y0) / res) + 1)):
            cy = y0 + (j + 0.5) * res
            for i in range(max(0, int((zx0 - x0) / res)), min(w, int((zx1 - x0) / res) + 1)):
                cx = x0 + (i + 0.5) * res
                if inside(cx, cy, ring) or (margin > 0 and edge_distance(cx, cy, ring) <= margin):
                    grid[h - 1 - j][i] = True
    return w, h, x0, y0, grid


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("zones")
    ap.add_argument("--out", required=True, help="輸出檔名的前綴（不含副檔名）")
    ap.add_argument("--platform", default="quadruped", help="platforms.yaml 的名稱：畫這個平台不能進的區域")
    ap.add_argument("--resolution", type=float, default=0.1, help="m／格")
    # 要小於規劃器移開觀察點時留的 0.5 m（safeAnchor），不然區域邊上的任務點會落在遮罩裡、狗走不到
    ap.add_argument("--margin", type=float, default=0.3, help="區域往外多擋幾公尺（< 0.5）")
    ap.add_argument("--pad", type=float, default=2.0, help="整張圖比所有區域的範圍多留幾公尺")
    ap.add_argument("--like", help="照這張 map_server 地圖（yaml）的格網產生（解析度、原點、大小一樣；--resolution、--pad 不用）。"
                                    "禁區當 Nav2 costmap 的一層（排在膨脹層前）時要和靜態地圖同一個格網（2026-11-30）")
    a = ap.parse_args()

    zones, bounds = load_zones(a.zones, a.platform)
    like = grid_of(a.like) if a.like else None
    w, h, ox, oy, grid = rasterize(zones, bounds, a.resolution, a.margin, a.pad, like)
    if like:
        a.resolution = like[0]
    base = os.path.basename(a.out)
    with open(a.out + ".pgm", "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode())
        f.write(bytes(0 if c else 254 for row in grid for c in row))
    with open(a.out + ".yaml", "w", encoding="utf-8") as f:
        f.write(f"# Nav2 keepout mask：{a.zones} 裡 no_entry 含 {a.platform} 的區域（往外 {a.margin} m）\n"
                f"image: {base}.pgm\nmode: trinary\nresolution: {a.resolution}\norigin: [{ox:.3f}, {oy:.3f}, 0.0]\n"
                f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    with open(a.out + "_nav2.yaml", "w", encoding="utf-8") as f:
        f.write(f"""# 加進每隻狗的 nav2_params（namespace 底下）；mask 由 filter_mask_server 讀 {base}.yaml
# global_costmap、local_costmap 的 plugins 後面加 filters: ["keepout_filter"]
global_costmap:
  global_costmap:
    ros__parameters:
      filters: ["keepout_filter"]
      keepout_filter:
        plugin: "nav2_costmap_2d::KeepoutFilter"
        enabled: True
        filter_info_topic: "costmap_filter_info"
local_costmap:
  local_costmap:
    ros__parameters:
      filters: ["keepout_filter"]
      keepout_filter:
        plugin: "nav2_costmap_2d::KeepoutFilter"
        enabled: True
        filter_info_topic: "costmap_filter_info"
filter_mask_server:
  ros__parameters:
    yaml_filename: "{base}.yaml"
    topic_name: "keepout_filter_mask"
    frame_id: "map"
costmap_filter_info_server:
  ros__parameters:
    type: 0                      # 0 = keepout
    filter_info_topic: "costmap_filter_info"
    mask_topic: "keepout_filter_mask"
    base: 0.0
    multiplier: 1.0
# 另外要起 nav2_map_server 的 map_server（名稱 filter_mask_server）、costmap_filter_info_server，交給 lifecycle_manager 管
""")
    blocked = sum(c for row in grid for c in row)
    print(f"{a.out}.pgm {w}×{h}（{a.resolution} m／格，原點 ({ox:.1f}, {oy:.1f})）：{len(zones)} 個區域 "
          f"{', '.join(z for z, _ in zones)}，{blocked} 格禁入；Nav2 片段 {a.out}_nav2.yaml")


if __name__ == "__main__":
    main()
