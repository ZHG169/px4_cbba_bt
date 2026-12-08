#!/usr/bin/env python3
"""Gazebo 裡的禁狗區、禁飛區範圍（2026-11-30，使用者：Gazebo 看不到禁區，效果出不來；2026-12-08 加禁飛區）。

在 sim 容器跑：讀場域的 zones.geojson，no_entry 含 quadruped 的區域在地面鋪一片半透明紅色薄板、含 uav 的鋪藍色（只有外觀、
沒有碰撞），生成完就結束。只影響 Gazebo 的畫面；禁區的作用在 Nav2 的 KeepoutFilter、CBBA 的區域檢查、uav_adapter 的繞行。

    python3 zone_overlay.py --world yard --zones site-config/yard/zones.geojson
"""
import argparse
import json

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.transport13 import Node as GzNode

SDF = """<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>
<link name="l"><visual name="v"><geometry><box><size>{sx} {sy} 0.02</size></box></geometry>
<transparency>0.55</transparency><cast_shadows>false</cast_shadows>
<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual></link></model></sdf>"""
# 平台 → 顏色（label_gazebo.py、animate_group.py 的圖例同色）
COLORS = {"quadruped": "0.9 0.2 0.2", "uav": "0.15 0.4 0.95"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--zones", required=True)
    ap.add_argument("--platform", default="quadruped,uav", help="畫哪些平台的禁入區（逗號分隔）")
    a = ap.parse_args()
    node = GzNode()
    feats = json.load(open(a.zones, encoding="utf-8")).get("features", [])
    for f in feats:
        props = f.get("properties") or {}
        plats = [p for p in a.platform.split(",") if p in props.get("no_entry", [])]
        if not plats:
            continue
        ring = f["geometry"]["coordinates"][0]
        xs, ys = [p[0] for p in ring], [p[1] for p in ring]
        # 區域都是和座標軸對齊的矩形（yard）；其他形狀用外接矩形近似（只是畫面）
        name = f"zone_{props.get('id', 'Z')}"
        req = EntityFactory()
        req.sdf = SDF.format(name=name, sx=max(xs) - min(xs), sy=max(ys) - min(ys), rgb=COLORS.get(plats[0], "0.5 0.5 0.5"))
        req.name = name
        req.allow_renaming = False
        req.pose.position.x = (min(xs) + max(xs)) / 2
        req.pose.position.y = (min(ys) + max(ys)) / 2
        req.pose.position.z = 0.02 if plats[0] == "quadruped" else 0.03
        ok, rep = node.request(f"/world/{a.world}/create", req, EntityFactory, Boolean, 3000)
        print(f"{name}：{'生成' if ok and rep.data else '沒有生成（可能已經有了）'}", flush=True)


if __name__ == "__main__":
    main()
