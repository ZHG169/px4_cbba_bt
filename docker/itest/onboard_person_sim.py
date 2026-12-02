#!/usr/bin/env python3
"""無人機機上相機看到人（入侵者）的模擬（2026-12-02，2-1b M3 的「跟著會動的目標走」；在 uavN 容器執行，itest.py 會自動啟動）。

讀這台的位置（/<ns>/robot_state，map ENU，px4_state_bridge 發）與現場狀態（--world，itest.py 每秒改寫的 world_now.json 的 persons），
人在下視相機範圍內（水平距離 ≤ --radius）就每 1/hz 秒發一筆 Detection 到 /<ns>/detection：
  detector person_yolo_v1、label person、source robot_camera:<ns>/down_cam、track_id = 機上偵測器自己的編號（1000 ＋ 人的追蹤編號：
  和固定監視器的編號不同，要靠位置對上）、position = 人的位置。
這個話題 cbba_node 會轉給閘道（event_manager 當成機器人鏡頭的證據），uav_adapter 的 track 也拿來跟目標。
只看距離、不算遮蔽與高度；Gazebo 裡的入侵者方塊（intruder_actor.py）只是畫面。

    python3 onboard_person_sim.py --ns uav1 --world <out>/world_now.json [--radius 8] [--hz 2]
"""
import argparse
import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from swarm_interfaces.msg import Detection, RobotState


class OnboardPersonSim(Node):
    def __init__(self, ns, world_path, radius, hz):
        super().__init__(f"{ns}_onboard_person_sim")
        self.ns = ns
        self.world_path = world_path
        self.radius = radius
        self.pos = None
        self.agent_id = 0
        self.seq = 0
        self.seen = set()
        self.pub = self.create_publisher(Detection, f"/{ns}/detection", QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(RobotState, f"/{ns}/robot_state", self.on_state, 10)
        self.create_timer(1.0 / hz, self.tick)
        self.get_logger().info(f"機上相機看人（模擬）：半徑 {radius:g} m，現場狀態 {world_path}")

    def on_state(self, m):
        self.pos = (m.position.x, m.position.y)
        self.agent_id = m.agent_id

    def persons(self):
        try:
            with open(self.world_path, encoding="utf-8") as f:
                doc = json.load(f)
        except (OSError, ValueError):
            return []
        return doc.get("persons", []) if isinstance(doc, dict) else []

    def tick(self):
        if self.pos is None:
            return
        for p in self.persons():
            if math.hypot(p["x"] - self.pos[0], p["y"] - self.pos[1]) > self.radius:
                continue
            now = time.time()
            self.seq += 1
            d = Detection()
            d.t.sec, d.t.nanosec = int(now), int((now % 1) * 1e9)
            d.detector = "person_yolo_v1"
            d.source = f"robot_camera:{self.ns}/down_cam"
            d.label = "person"
            d.score = 0.9
            d.track_id = 1000 + int(p.get("track", 0))
            d.position_valid = True
            d.position.x, d.position.y = float(p["x"]), float(p["y"])
            d.attrs = json.dumps({"sim": "onboard_person_sim", "name": p.get("name", "")})
            self.pub.publish(d)
            if p.get("name") not in self.seen:
                self.seen.add(p.get("name"))
                self.get_logger().info(f"看到 {p.get('name')}（{p['x']:.1f}, {p['y']:.1f}），機上編號 {d.track_id}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", required=True)
    ap.add_argument("--world", required=True)
    ap.add_argument("--radius", type=float, default=8.0)
    ap.add_argument("--hz", type=float, default=2.0)
    a = ap.parse_args()
    rclpy.init()
    node = OnboardPersonSim(a.ns, a.world, a.radius, a.hz)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # itest 結束時 pkill
        pass


if __name__ == "__main__":
    main()
