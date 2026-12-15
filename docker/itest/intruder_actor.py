#!/usr/bin/env python3
"""Gazebo 裡的入侵者替身（2026-11-30，使用者：Gazebo 看不到入侵者，用不同顏色的方塊）。

在 sim 容器跑：生成一個紅色直立方塊（人的大小），照 itest 的入侵者路線（path、speed）走，走完停 stay 秒後刪掉。
時間和 itest 的 intruder_at 一樣用牆上時間（--start 是出現的 epoch），所以和監視器模擬（fixed_camera.py）看到的位置一致。
只動 Gazebo 的畫面；偵測照舊由 fixed_camera.py 依 world_now.json 送，這裡不送偵測。

    python3 intruder_actor.py --world yard --name P1 --path '[[-20, 15], [0, 15]]' --speed 0.5 --stay 20 --start 1795...
"""
import argparse
import json
import math
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode

BOX_SDF = """<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>
<link name="body"><visual name="v"><geometry><box><size>0.5 0.5 1.7</size></box></geometry>
<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual></link></model></sdf>"""
HALF_HEIGHT = 0.85


def position(path, speed, t, stay):
    """沿 path 以 speed 走；點可以是 [x, y, 站幾秒]（中途停留，2026-12-14），走完停 stay 秒後離開（None）。和 itest.py 的 intruder_at 同一個算法"""
    speed = max(speed, 0.05)
    if t < 0:
        return None
    for i, (a, b) in enumerate(zip(path, path[1:])):
        seg = math.hypot(b[0] - a[0], b[1] - a[1]) / speed
        if t <= seg:
            k = t / seg if seg > 1e-6 else 1.0
            return a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k
        t -= seg
        w = float(b[2]) if len(b) > 2 and i + 2 < len(path) else 0.0
        if t <= w:
            return tuple(b[:2])
        t -= w
    return tuple(path[-1][:2]) if t <= stay else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--name", required=True)
    ap.add_argument("--path", required=True, help="JSON：[[x, y], …]；點可以是 [x, y, 站幾秒]（中途停留）")
    ap.add_argument("--speed", type=float, default=0.6)
    ap.add_argument("--stay", type=float, default=10.0)
    ap.add_argument("--start", type=float, required=True, help="出現的時間（epoch 秒）")
    ap.add_argument("--hz", type=float, default=5.0)
    ap.add_argument("--color", default="0.85 0.05 0.05", help="RGB（路人 bystander 用灰藍色，2026-12-02）")
    a = ap.parse_args()
    path = json.loads(a.path)
    speed = max(a.speed, 0.05)
    model = f"intruder_{a.name}"
    node = GzNode()
    while time.time() < a.start:
        time.sleep(0.05)
    x, y = path[0]
    req = EntityFactory()
    req.sdf = BOX_SDF.format(name=model, color=a.color)
    req.name = model
    req.allow_renaming = False
    req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, HALF_HEIGHT
    ok, rep = node.request(f"/world/{a.world}/create", req, EntityFactory, Boolean, 3000)
    print(f"{model} 生成在 ({x:g}, {y:g})：{'成功' if ok and rep.data else '失敗（可能已經有了）'}", flush=True)
    while True:
        p = position(path, speed, time.time() - a.start, a.stay)
        if p is None:
            break
        pose = Pose()
        pose.name = model
        pose.position.x, pose.position.y, pose.position.z = p[0], p[1], HALF_HEIGHT
        node.request(f"/world/{a.world}/set_pose", pose, Pose, Boolean, 200)
        time.sleep(1.0 / a.hz)
    ent = Entity()
    ent.name = model
    ent.type = Entity.MODEL
    node.request(f"/world/{a.world}/remove", ent, Entity, Boolean, 3000)
    print(f"{model} 離開、刪掉", flush=True)


if __name__ == "__main__":
    main()
