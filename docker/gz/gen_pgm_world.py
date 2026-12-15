#!/usr/bin/env python3
"""Nav2 的佔據地圖（pgm＋yaml）→ Gazebo 室內世界（2026-12-13，docs/sim_8f_plan.md）

照伯宇 v60_sim/scripts/make_pgm_world.py 的做法重寫（容器裡沒有 scipy，只用 numpy、PIL）：
  掃描圖 → 挖開 clear_rects 的門洞 → 佔用格去雜點（3×3 鄰居數、連通塊面積）→ 加厚 → 同一列的連續格合併成矩形、往下合併
  → 每個矩形擠出成牆（一個 OBJ mesh，碰撞也用它）
產生：
  docker/gz/models/<world>_walls/   牆（model.sdf、meshes/walls.obj、materials/textures/wall.png）
  docker/gz/worlds/<world>.sdf      世界：和 yard 一樣的物理（ode 4 ms，PX4 SITL 用）、光源、地面、俯瞰錄影攝影機（CameraVideoRecorder，
                                    /<world>/overview/record_video）、無人機起降點標記、牆
  <site_dir>/map.pgm、map.yaml      清理過的牆（和 Gazebo 的牆完全一樣）：狗的 Nav2 靜態地圖、無人機 uav_adapter 的室內繞行（GridRouter）共用
用法（sim 容器，要 numpy、PIL）：python3 docker/gz/gen_pgm_world.py docker/gz/8f_layout.yaml
"""
import math
import os
import sys
from collections import deque

import numpy as np
import yaml
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))


def load_map(path):
    meta = yaml.safe_load(open(path, encoding="utf-8"))
    img = np.array(Image.open(os.path.join(os.path.dirname(path), meta["image"])).convert("L"))
    return meta, img


def components(occ, min_px):
    """8 連通的佔用格，面積 < min_px 的丟掉（scipy.ndimage.label 的替代：BFS）"""
    keep = np.zeros_like(occ)
    seen = np.zeros_like(occ)
    H, W = occ.shape
    for r0, c0 in zip(*np.nonzero(occ)):
        if seen[r0, c0]:
            continue
        cells, q = [], deque([(r0, c0)])
        seen[r0, c0] = True
        while q:
            r, c = q.popleft()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < H and 0 <= cc < W and occ[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        q.append((rr, cc))
        if len(cells) >= min_px:
            rs, cs = zip(*cells)
            keep[list(rs), list(cs)] = True
    return keep


def shift(a, dr, dc):
    """a 往 (dr, dc) 平移，邊界補 False（不像 np.roll 會繞回另一邊）"""
    out = np.zeros_like(a)
    H, W = a.shape
    out[max(dr, 0):H + min(dr, 0), max(dc, 0):W + min(dc, 0)] = a[max(-dr, 0):H + min(-dr, 0), max(-dc, 0):W + min(-dc, 0)]
    return out


def clean_walls(img, meta, wc, res, ox, oy):
    H, W = img.shape
    img = img.copy()
    for x0, y0, x1, y1 in wc.get("clear_rects", []):   # 門洞：牆和 Nav2 地圖都挖開
        img[int(H - 1 - (y1 - oy) / res):int(H - 1 - (y0 - oy) / res) + 1,
            int((x0 - ox) / res):int((x1 - ox) / res) + 1] = 254
    occ = img <= int(255 * (1 - meta["occupied_thresh"]))   # negate 0：佔據機率 = (255 − 值) / 255
    nb = sum(shift(occ, dr, dc).astype(np.int16) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if (dr, dc) != (0, 0))
    occ &= nb >= wc["min_neighbours"]
    occ = components(occ, wc["min_component_px"])
    for _ in range(wc["dilate_px"]):
        occ = np.logical_or.reduce([shift(occ, dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1)])
    return occ


def rectangles(occ):
    """同一列的連續格 → 線段；上下列一樣的線段往下合併 → 矩形 (r0, r1, c0, c1)，[r0, r1)、[c0, c1)"""
    H = occ.shape[0]

    def runs(row):
        d = np.diff(np.concatenate(([0], row.astype(np.int8), [0])))
        return list(zip(np.flatnonzero(d == 1).tolist(), np.flatnonzero(d == -1).tolist()))
    rects, open_ = [], {}
    for r in range(H + 1):
        cur = set(runs(occ[r])) if r < H else set()
        for k in [k for k in open_ if k not in cur]:
            rects.append((open_.pop(k), r) + k)
        for k in cur:
            open_.setdefault(k, r)
    return rects


def write_walls(world, rects, height, res, ox, oy, H):
    mdir = os.path.join(HERE, "models", f"{world}_walls")
    os.makedirs(os.path.join(mdir, "meshes"), exist_ok=True)
    os.makedirs(os.path.join(mdir, "materials", "textures"), exist_ok=True)

    def xy(c, r):   # 格子角 → map（m）；第 0 列在最上面（y 最大）
        return ox + c * res, oy + (H - r) * res
    lines = [f"# {world} 的牆，docker/gz/gen_pgm_world.py 產生", "mtllib walls.mtl", "usemtl wall",
             "vn 0 0 1", "vn 0 -1 0", "vn 1 0 0", "vn 0 1 0", "vn -1 0 0"]
    faces = [((5, 6, 7, 8), 1), ((1, 2, 6, 5), 2), ((2, 3, 7, 6), 3), ((3, 4, 8, 7), 4), ((4, 1, 5, 8), 5)]   # 上、南、東、北、西
    nv = nt = 0
    for r0, r1, c0, c1 in rects:
        x0, y1 = xy(c0, r0)
        x1, y0 = xy(c1, r1)
        corners = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0),
                   (x0, y0, height), (x1, y0, height), (x1, y1, height), (x0, y1, height)]
        lines += ["v %.3f %.3f %.3f" % c for c in corners]
        for quad, ni in faces:
            for vi in quad:
                x, y, z = corners[vi - 1]
                lines.append("vt %.3f %.3f" % ((x, y) if ni == 1 else ((x if ni in (2, 4) else y), z)))
            a, b, c, d = [nv + vi for vi in quad]
            ta, tb, tc, td = nt + 1, nt + 2, nt + 3, nt + 4
            lines += [f"f {a}/{ta}/{ni} {b}/{tb}/{ni} {c}/{tc}/{ni}", f"f {a}/{ta}/{ni} {c}/{tc}/{ni} {d}/{td}/{ni}"]
            nt += 4
        nv += 8
    open(os.path.join(mdir, "meshes", "walls.obj"), "w").write("\n".join(lines) + "\n")
    open(os.path.join(mdir, "meshes", "walls.mtl"), "w").write(
        "newmtl wall\nKd 0.80 0.80 0.78\nmap_Kd ../materials/textures/wall.png\n")
    # 水泥感的紋理＋1 m 淡格線（伯宇：純灰的牆讓相機沒東西可對）；模糊用平均代替 gaussian_filter
    t = np.random.default_rng(0).normal(0.72, 0.07, (256, 256))
    t = sum(np.roll(np.roll(t, dr, 0), dc, 1) for dr in (-1, 0, 1) for dc in (-1, 0, 1)) / 9.0
    t[::64, :] -= 0.12
    t[:, ::64] -= 0.12
    Image.fromarray((np.clip(t, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(
        os.path.join(mdir, "materials", "textures", "wall.png"))
    open(os.path.join(mdir, "model.config"), "w").write(
        f'<?xml version="1.0"?>\n<model><name>{world}_walls</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>\n'
        f"  <description>{world} 的牆（Nav2 地圖擠出）</description></model>\n")
    open(os.path.join(mdir, "model.sdf"), "w").write(f"""<?xml version="1.0"?>
<sdf version="1.9"><model name="{world}_walls"><static>true</static><link name="link">
  <collision name="c"><geometry><mesh><uri>model://{world}_walls/meshes/walls.obj</uri></mesh></geometry></collision>
  <visual name="v"><geometry><mesh><uri>model://{world}_walls/meshes/walls.obj</uri></mesh></geometry>
    <material><ambient>0.8 0.8 0.78 1</ambient><diffuse>0.8 0.8 0.78 1</diffuse>
      <pbr><metal><albedo_map>model://{world}_walls/materials/textures/wall.png</albedo_map><metalness>0.0</metalness><roughness>0.9</roughness></metal></pbr></material></visual>
</link></model></sdf>
""")


def world_sdf(world, L, extent):
    x0, x1, y0, y1 = extent
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    h = float(L.get("overview", {}).get("height", 60.0))
    # 1280 × 720：水平視角要同時蓋住寬（x）與高（y × 16/9），四邊各留 2 m
    half = max((x1 - x0) / 2 + 2.0, ((y1 - y0) / 2 + 2.0) * 16.0 / 9.0)
    fov = 2.0 * math.atan(half / h)
    pad = L.get("uav_pad") or {}
    pad_sdf = ""
    if pad:
        pad_sdf = f"""    <model name="{pad['name']}">
      <static>true</static>
      <pose>{pad['x']} {pad['y']} 0.005 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><cylinder><radius>0.6</radius><length>0.01</length></cylinder></geometry>
          <material><ambient>0.95 0.85 0.3 1</ambient><diffuse>0.95 0.85 0.3 1</diffuse></material></visual>
      </link>
    </model>
"""
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- {world}：docker/gz/gen_pgm_world.py 從 {os.path.basename(L['source_map'])} 產生，不要直接改（改 docker/gz/{world}_layout.yaml） -->
<sdf version="1.9">
  <world name="{world}">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.8 0.85 0.9 1</background>
      <shadows>false</shadows>
    </scene>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.6 0.6 0.57 1</ambient><diffuse>0.6 0.6 0.57 1</diffuse></material>
        </visual>
      </link>
    </model>
    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 -0 0</pose>
      <cast_shadows>false</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.904 0.904 0.904 1</diffuse>
      <specular>0.271 0.271 0.271 1</specular>
      <attenuation><range>2000</range><linear>0</linear><constant>1</constant><quadratic>0</quadratic></attenuation>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>
    <model name="overview_camera">
      <static>true</static>
      <pose>{cx:.2f} {cy:.2f} {h:g} 0 1.5708 1.5708</pose>
      <link name="link">
        <sensor name="overview" type="camera">
          <always_on>true</always_on>
          <update_rate>15</update_rate>
          <topic>/{world}/overview/image</topic>
          <camera>
            <horizontal_fov>{fov:.4f}</horizontal_fov>
            <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>500</far></clip>
          </camera>
          <plugin filename="gz-sim-camera-video-recorder-system" name="gz::sim::systems::CameraVideoRecorder">
            <service>/{world}/overview/record_video</service>
            <use_sim_time>true</use_sim_time>
            <fps>15</fps>
            <bitrate>4000000</bitrate>
          </plugin>
        </sensor>
      </link>
    </model>
{pad_sdf}    <include><uri>model://{world}_walls</uri><name>walls</name><pose>0 0 0 0 0 0</pose></include>
  </world>
</sdf>
"""


def main():
    layout = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "8f_layout.yaml")
    L = yaml.safe_load(open(layout, encoding="utf-8"))
    world, wc = L["world"], L["walls"]
    meta, img = load_map(os.path.join(REPO, L["source_map"]))
    res = float(meta["resolution"])
    ox, oy = (float(v) for v in meta["origin"][:2])
    H, W = img.shape
    occ = clean_walls(img, meta, wc, res, ox, oy)
    rects = rectangles(occ)
    write_walls(world, rects, float(wc["height"]), res, ox, oy, H)
    # 世界的範圍：有牆的格子（掃描圖的邊緣是未知，不算）
    rows, cols = np.nonzero(occ)
    extent = (ox + cols.min() * res, ox + (cols.max() + 1) * res, oy + (H - rows.max() - 1) * res, oy + (H - rows.min()) * res)
    open(os.path.join(HERE, "worlds", f"{world}.sdf"), "w").write(world_sdf(world, L, extent))
    site = os.path.join(REPO, L["site_dir"])
    os.makedirs(site, exist_ok=True)
    Image.fromarray(np.where(occ, 0, 254).astype(np.uint8)).save(os.path.join(site, "map.pgm"))
    open(os.path.join(site, "map.yaml"), "w").write(
        f"# docker/gz/gen_pgm_world.py 從 {os.path.basename(L['source_map'])} 產生：清理過的牆，和 Gazebo 的牆一樣\n"
        f"# （狗的 Nav2 靜態地圖、無人機 uav_adapter 的室內繞行共用）\n"
        f"image: map.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox}, {oy}, 0.0]\nnegate: 0\n"
        f"occupied_thresh: {meta['occupied_thresh']}\nfree_thresh: {meta['free_thresh']}\n")
    print(f"{world}：地圖 {W}×{H} 格 @ {res} m、原點 ({ox:.2f}, {oy:.2f})；牆 {int(occ.sum())} 格 → {len(rects)} 個矩形；"
          f"範圍 x {extent[0]:.1f}～{extent[1]:.1f}、y {extent[2]:.1f}～{extent[3]:.1f} m")


if __name__ == "__main__":
    main()
