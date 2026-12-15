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
  alarms    [{name, alarm, x, y}]    感測告警（2026-12-10）：gas → gas_detector／label gas（source sensor）、gauge → gauge_analytics／
                                     gauge_abnormal（scada）、thermal → thermal_hotspot／hot_spot（熱像攝影機）；處理完才不送
固定監視器看距離與扇形視野；--map（Nav2 的 map.yaml，2026-12-13 8F 室內）有給時牆會擋（從監視器到目標的直線經過牆就看不到），
沒給時不算遮蔽（yard 是戶外）。--cameras：JSON [{id, x, y, radius, yaw_deg?, fov_deg?}]（可以是空的：只發巡檢需求；
yaw_deg 朝向〔ENU，0 = +x〕、fov_deg 水平視角，沒給 = 360°，2026-12-09）。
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


class WallMap:
    """Nav2 的 map.yaml＋pgm：直線上有沒有牆（2026-12-13，8F）。地面站容器沒有 PIL、numpy：自己讀 P5 的 pgm"""

    def __init__(self, path):
        import os
        import yaml
        meta = yaml.safe_load(open(path, encoding="utf-8"))
        with open(os.path.join(os.path.dirname(path), meta["image"]), "rb") as f:
            data = f.read()
        fields, pos = [], 0
        while len(fields) < 4:   # P5、寬、高、最大值（中間可能有 # 註解）
            while data[pos:pos + 1].isspace():
                pos += 1
            if data[pos:pos + 1] == b"#":
                pos = data.index(b"\n", pos) + 1
                continue
            end = pos
            while not data[end:end + 1].isspace():
                end += 1
            fields.append(data[pos:end])
            pos = end
        if fields[0] != b"P5" or int(fields[3]) != 255:
            raise ValueError(f"只支援 8 位元的 P5 pgm：{fields[0]!r}")
        self.w, self.h = int(fields[1]), int(fields[2])
        self.px = data[pos + 1:pos + 1 + self.w * self.h]
        self.limit = int(255 * (1 - float(meta.get("occupied_thresh", 0.65))))
        self.res = float(meta["resolution"])
        self.ox, self.oy = (float(v) for v in meta["origin"][:2])

    def wall(self, x, y):
        c = int((x - self.ox) / self.res)
        r = self.h - 1 - int((y - self.oy) / self.res)
        return 0 <= r < self.h and 0 <= c < self.w and self.px[r * self.w + c] <= self.limit

    def blocked(self, x0, y0, x1, y1):
        # 監視器貼在牆上（離牆面 0.2～0.3 m）：起點附近 0.4 m、終點附近 0.2 m 不看
        d = math.hypot(x1 - x0, y1 - y0)
        step = self.res / 2.0
        t = 0.4
        while t < d - 0.2:
            if self.wall(x0 + (x1 - x0) * t / d, y0 + (y1 - y0) * t / d):
                return True
            t += step
        return False


class GcsSim(Node):
    def __init__(self, cameras, world_path, hz, wall_map=None):
        super().__init__("itest_fixed_camera")
        self.cameras = cameras
        self.walls = WallMap(wall_map) if wall_map else None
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

    def sees(self, cam, x, y):
        """在範圍內（radius）而且在扇形視野裡（yaw_deg、fov_deg；2026-12-09，畫面上畫成扇形；沒給 = 360°）；有牆的地圖時不被牆擋"""
        if self.walls is not None and self.walls.blocked(cam["x"], cam["y"], x, y):
            return False
        dx, dy = x - cam["x"], y - cam["y"]
        # min_range（2026-12-14，8F）：裝在 3 m 高、往下 15° 的監視器，腳下 2.4 m 內看不到（伯宇 cam_coverage）
        if math.hypot(dx, dy) > cam["radius"] or math.hypot(dx, dy) < float(cam.get("min_range", 0.0)):
            return False
        fov = float(cam.get("fov_deg", 360.0))
        if fov >= 359.0:
            return True
        off = (math.degrees(math.atan2(dy, dx)) - float(cam.get("yaw_deg", 0.0)) + 180.0) % 360.0 - 180.0
        return abs(off) <= fov / 2.0

    def tick(self):
        w = self.world()
        for cam in self.cameras:
            for kind, items in (("fire", w.get("fires") or []), ("person", w.get("persons") or [])):
                for it in items:
                    if not self.sees(cam, it["x"], it["y"]):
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
        # 感測告警（2026-12-10，s4）：還沒處理完的每一筆都持續送（event_manager 要連續的偵測累積到門檻）
        for a in w.get("alarms") or []:
            det, src, kind, label = {"gas": ("gas_detector", f"gas_{a['name']}", "sensor", "gas"),
                                     "gauge": ("gauge_analytics", "scada", "scada", "gauge_abnormal"),
                                     "thermal": ("thermal_hotspot", "cam_thermal", "fixed_camera", "hot_spot")}[a["alarm"]]
            if ("alarm", a["name"]) not in self.seen:
                self.seen.add(("alarm", a["name"]))
                self.get_logger().info(f"告警 {a['name']}（{a['alarm']}）({a['x']:.1f}, {a['y']:.1f})")
            self.send(det, src, label, a["x"], a["y"], score=0.9, attrs={"source_kind": kind, "alarm": a["name"]})
        for r in w.get("requests") or []:
            if r["name"] in self.sent_requests:
                continue
            self.sent_requests.add(r["name"])
            self.get_logger().info(f"巡檢需求 {r['name']} ({r['x']:.1f}, {r['y']:.1f})")
            # 指定平台（2026-12-09）：platform uav → operator_request_air、quadruped → operator_request_ground（各自的事件種類、範本）
            # uav_team／quadruped_team（2026-12-13）：一件事要同一種平台的三台（範本 inspection_team_air／_ground）
            det = {"uav": "operator_request_air", "quadruped": "operator_request_ground",
                   "uav_team": "operator_request_team_air", "quadruped_team": "operator_request_team_ground"}.get(
                r.get("platform", ""), "operator_request")
            self.send(det, "operator", "inspection", r["x"], r["y"], score=0.99,
                      attrs={"source_kind": "operator", "request": r["name"]})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cameras", required=True)
    ap.add_argument("--world", "--fires", dest="world", required=True)
    ap.add_argument("--hz", type=float, default=2.0)
    ap.add_argument("--map", default="", help="Nav2 的 map.yaml：牆會擋視線（室內場）；沒給 = 不算遮蔽")
    a = ap.parse_args()
    rclpy.init()
    node = GcsSim(json.loads(a.cameras), a.world, a.hz, a.map or None)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
