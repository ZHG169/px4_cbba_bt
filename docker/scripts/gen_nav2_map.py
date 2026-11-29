#!/usr/bin/env python3
"""場景 → Nav2 的靜態地圖（2026-11-29，B 模式：真 Nav2＋運動學身體，docs/dog_nav2_b_mode.md）

讀 docker/gz/worlds/<場景>_env.sdf.inc 每個 model 的 box／cylinder，**底部低於 --max-bottom（1.0 m）、頂部高於 --min-top
（0.15 m）** 的當障礙畫進占用格（狗走不過去）；鋼構棚頂（底部 5 m）、管架（照實際高度）、平放的起降板（太矮）自動排除。
範圍照 site-config/<場景>/zones.geojson 的最外圈（yard：Z_YARD）外加 --pad，或 --extent W H（以原點為中心，照伯宇的
yard_layout.yaml：圍牆內 100 × 80 m）。--obstacle NAME：不管高度一律畫成障礙（伯宇的 yard 把起降板 uav_pad 畫進地圖，狗不踩上去；
2026-11-29 對齊他的 make_yard.py：除了解析度、範圍，兩邊的障礙完全一樣）。座標和 Gazebo、zones.geojson 同一個 map（ENU、公尺），
所以和 zones_to_keepout.py 的遮罩、event_manager 的站位都對得上。只用標準庫。

    python3 gen_nav2_map.py --world docker/gz/worlds/yard_env.sdf.inc --zones site-config/yard/zones.geojson --out <目錄>/map

產生 map.pgm、map.yaml（map_server 用；黑 = 占用、白 = 空）
"""
import argparse
import json
import math
import re


def load_obstacles(path, max_bottom, min_top, always=()):
    """[(name, 形狀)]：形狀是 ("box", x, y, yaw, hx, hy) 或 ("cyl", x, y, r)"""
    text = open(path, encoding="utf-8").read()
    out = []
    for m in re.finditer(r'<model name="([^"]+)">(.*?)</model>', text, re.S):
        name, body = m.group(1), m.group(2)
        pose = re.search(r"<pose>([^<]+)</pose>", body)
        if not pose:
            continue
        v = [float(s) for s in pose.group(1).split()]
        x, y, z, yaw = v[0], v[1], v[2], (v[5] if len(v) > 5 else 0.0)
        box = re.search(r"<box>\s*<size>([^<]+)</size>", body)
        cyl = re.search(r"<cylinder>\s*<radius>([^<]+)</radius>\s*<length>([^<]+)</length>", body)
        if box:
            sx, sy, sz = (float(s) for s in box.group(1).split())
            bottom, top = z - sz / 2, z + sz / 2
            shape = ("box", x, y, yaw, sx / 2, sy / 2)
        elif cyl:
            r, h = float(cyl.group(1)), float(cyl.group(2))
            bottom, top = z - h / 2, z + h / 2
            shape = ("cyl", x, y, r)
        else:
            continue
        if (bottom < max_bottom and top > min_top) or name in always:
            out.append((name, shape))
    return out


def extent(zones_path, pad):
    with open(zones_path, encoding="utf-8") as f:
        doc = json.load(f)
    xs, ys = [], []
    for feat in doc.get("features", []):
        for p in (feat.get("geometry") or {}).get("coordinates", [[]])[0]:
            xs.append(float(p[0]))
            ys.append(float(p[1]))
    return min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad


def occupied(shape, x, y):
    if shape[0] == "cyl":
        return math.hypot(x - shape[1], y - shape[2]) <= shape[3]
    _, cx, cy, yaw, hx, hy = shape
    dx, dy = x - cx, y - cy
    lx = dx * math.cos(yaw) + dy * math.sin(yaw)
    ly = -dx * math.sin(yaw) + dy * math.cos(yaw)
    return abs(lx) <= hx and abs(ly) <= hy


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", required=True, help="<場景>_env.sdf.inc")
    ap.add_argument("--zones", required=True, help="site-config/<場景>/zones.geojson（只用來定範圍）")
    ap.add_argument("--out", required=True, help="輸出檔名的前綴（不含副檔名）")
    ap.add_argument("--resolution", type=float, default=0.1)
    ap.add_argument("--pad", type=float, default=2.0)
    ap.add_argument("--max-bottom", type=float, default=1.0, help="底部低於這個高度才算障礙（狗的高度）")
    ap.add_argument("--min-top", type=float, default=0.15, help="頂部高於這個高度才算障礙（太矮的板子不算）")
    ap.add_argument("--extent", type=float, nargs=2, metavar=("W", "H"),
                    help="範圍（以原點為中心的 W × H m，再加 --pad）；沒給照 zones.geojson 的最外圈")
    ap.add_argument("--obstacle", action="append", default=[], help="不管高度一律算障礙的 model 名稱（可以給多次）")
    a = ap.parse_args()
    obs = load_obstacles(a.world, a.max_bottom, a.min_top, set(a.obstacle))
    if a.extent:
        x0, x1, y0, y1 = -a.extent[0] / 2 - a.pad, a.extent[0] / 2 + a.pad, -a.extent[1] / 2 - a.pad, a.extent[1] / 2 + a.pad
    else:
        x0, x1, y0, y1 = extent(a.zones, a.pad)
    res = a.resolution
    w, h = int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res))
    pix = bytearray([254]) * (w * h)          # 白 = 空
    for _, shape in obs:
        if shape[0] == "cyl":
            bx0, bx1, by0, by1 = shape[1] - shape[3], shape[1] + shape[3], shape[2] - shape[3], shape[2] + shape[3]
        else:
            rr = math.hypot(shape[4], shape[5])
            bx0, bx1, by0, by1 = shape[1] - rr, shape[1] + rr, shape[2] - rr, shape[2] + rr
        for j in range(max(0, int((by0 - y0) / res)), min(h, int((by1 - y0) / res) + 1)):
            for i in range(max(0, int((bx0 - x0) / res)), min(w, int((bx1 - x0) / res) + 1)):
                if occupied(shape, x0 + (i + 0.5) * res, y0 + (j + 0.5) * res):
                    pix[(h - 1 - j) * w + i] = 0   # PGM 第一列是最上面（y 最大）
    with open(a.out + ".pgm", "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode())
        f.write(bytes(pix))
    name = a.out.split("/")[-1]
    with open(a.out + ".yaml", "w", encoding="utf-8") as f:
        f.write(f"image: {name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{x0:.3f}, {y0:.3f}, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    print(f"{a.out}.pgm：{w} × {h} 格（{res} m），障礙 {len(obs)} 個：" + "、".join(n for n, _ in obs))


if __name__ == "__main__":
    main()
