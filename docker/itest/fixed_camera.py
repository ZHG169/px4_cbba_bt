#!/usr/bin/env python3
"""itest demo 在地面站這一端的模擬（2026-11-26；在 cbba_gcs 執行，itest.py 會自動啟動）。

讀 --world 檔（itest.py 隨時改寫的現場狀態，JSON），每 1/hz 秒發偵測到 /gcs/detections（event_manager 的輸入，和閘道轉來的
機器人偵測同一個話題）：
  fires     [{name, x, y}]           火在某台固定監視器的範圍（radius）內 → detector fire_smoke_yolo、label fire、track_id 0
                                     （靠位置關聯，和無人機、狗看到的同一個火併成一個事件）
  persons   [{name, x, y, track}]    人（入侵者，2026-11-28）在某台監視器範圍內 → detector person_yolo_v1、label person、
                                     track_id = track（會移動：event_manager 靠 track_id 關聯、位置跟著更新）
  requests  [{name, x, y}]           值班、排程的巡檢需求（2026-11-28）：每個只發一次 → detector operator_request、
                                     label inspection、source operator（event_types 的 inspection_request → inspection_point）
固定監視器只看距離、不算遮蔽。--cameras：JSON [{id, x, y, radius}]（可以是空的：只發巡檢需求）。
舊格式（--world 是火的清單）照收。
"""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from swarm_interfaces.msg import Detection


class GcsSim(Node):
    def __init__(self, cameras, world_path, hz):
        super().__init__("itest_fixed_camera")
        self.cameras = cameras
        self.world_path = world_path
        self.pub = self.create_publisher(Detection, "/gcs/detections", QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.seq = 0
        self.seen = set()
        self.sent_requests = set()
        self.create_timer(1.0 / hz, self.tick)
        self.get_logger().info(f"固定監視器 {[c['id'] for c in cameras]}，現場狀態 {world_path}")

    def world(self):
        try:
            with open(self.world_path, encoding="utf-8") as f:
                doc = json.load(f)
        except (OSError, ValueError):
            return {}
        return {"fires": doc} if isinstance(doc, list) else doc

    def send(self, detector, source, label, x, y, track=0, score=0.9, attrs=None):
        now = time.time()
        self.seq += 1
        d = Detection()
        d.t.sec, d.t.nanosec = int(now), int((now % 1) * 1e9)
        d.detector = detector
        d.source = source
        d.label = label
        d.score = score
        d.track_id = int(track)
        d.position_valid = True
        d.position.x, d.position.y = float(x), float(y)
        d.attrs = json.dumps(attrs or {})
        d.detection_seq = self.seq
        d.received = d.t
        self.pub.publish(d)

    def tick(self):
        w = self.world()
        for cam in self.cameras:
            for kind, items in (("fire", w.get("fires") or []), ("person", w.get("persons") or [])):
                for it in items:
                    if math.hypot(it["x"] - cam["x"], it["y"] - cam["y"]) > cam["radius"]:
                        continue
                    key = (cam["id"], it["name"])
                    if key not in self.seen:
                        self.seen.add(key)
                        self.get_logger().info(f"{cam['id']} 看到 {it['name']}（{kind}）({it['x']:.1f}, {it['y']:.1f})")
                    if kind == "fire":
                        self.send("fire_smoke_yolo", cam["id"], "fire", it["x"], it["y"], attrs={"source_kind": "fixed_camera"})
                    else:
                        self.send("person_yolo_v1", cam["id"], "person", it["x"], it["y"], track=it.get("track", 0),
                                  attrs={"source_kind": "fixed_camera"})
        for r in w.get("requests") or []:
            if r["name"] in self.sent_requests:
                continue
            self.sent_requests.add(r["name"])
            self.get_logger().info(f"巡檢需求 {r['name']} ({r['x']:.1f}, {r['y']:.1f})")
            self.send("operator_request", "operator", "inspection", r["x"], r["y"], score=0.99,
                      attrs={"source_kind": "operator", "request": r["name"]})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cameras", required=True)
    ap.add_argument("--world", "--fires", dest="world", required=True)
    ap.add_argument("--hz", type=float, default=2.0)
    a = ap.parse_args()
    rclpy.init()
    node = GcsSim(json.loads(a.cameras), a.world, a.hz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
