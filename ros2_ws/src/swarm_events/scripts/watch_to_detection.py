#!/usr/bin/env python3
"""伯宇的相機程式（bt_ws 的 intruder_watch.py）→ swarm_events 的 Detection（2026-11-23，docs/event_pipeline_unification.md R8、接點 ②）

訂 /intruder_watch/detections（std_msgs/String，JSON 陣列；相機每一拍、每一個框一筆：cam、track、kind、label、x、y、conf、
counted、why…），把算進去的框（counted = true）轉成 swarm_interfaces/Detection 發到 /gcs/detections，交給 event_manager 的
L2 累積、L3 關聯。他的 Event（/event_bridge/events）不用：那是軌跡成立後才稀疏地送，event_manager 要持續的偵測。

    ros2 run swarm_events watch_to_detection.py [--ros-args -p in_topic:=... -p out_topic:=... -p floor:=0]

不改他的程式就能接上；之後 intruder_watch.py 直接發 Detection 時這支就不用了。
"""
import json

# 相機框的 label → (event_types.yaml 的偵測器, Detection 的 label)；名稱要和註冊表一致，不認得的偵測器 event_manager 會丟掉
LABELS = {
    "person": ("person_yolo_v1", "person"),
    "fire": ("fire_smoke_yolo", "fire"),
    "smoke": ("fire_smoke_yolo", "smoke"),
}


def to_detections(text, counted_only=True):
    """一則 /intruder_watch/detections（JSON 陣列）→ [dict(Detection 的欄位)]；壞掉的 JSON、不認得的 label 跳過"""
    try:
        boxes = json.loads(text)
    except ValueError:
        return []
    out = []
    for b in boxes if isinstance(boxes, list) else []:
        if not isinstance(b, dict) or (counted_only and not b.get("counted", False)):
            continue
        label = b.get("label") or b.get("kind")
        if label not in LABELS or "x" not in b or "y" not in b:
            continue
        detector, name = LABELS[label]
        attrs = {k: b[k] for k in ("cam", "r", "why") if k in b}
        if b.get("snapshot_uri"):
            attrs["snapshot_uri"] = b["snapshot_uri"]
        out.append(dict(detector=detector, label=name, source=f"fixed_camera:{b.get('cam', '')}",
                        score=float(b.get("conf", 0.0)), track_id=int(b.get("track") or 0),
                        x=float(b["x"]), y=float(b["y"]), attrs=json.dumps(attrs, separators=(",", ":"))))
    return out


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from swarm_interfaces.msg import Detection

    class Bridge(Node):
        def __init__(self):
            super().__init__("watch_to_detection")
            self.floor = int(self.declare_parameter("floor", 0).value)
            self.counted_only = bool(self.declare_parameter("counted_only", True).value)
            in_topic = self.declare_parameter("in_topic", "/intruder_watch/detections").value
            out_topic = self.declare_parameter("out_topic", "/gcs/detections").value
            self.pub = self.create_publisher(Detection, out_topic,
                                             QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(String, in_topic, self.on_boxes, 10)
            self.n = 0
            self.get_logger().info(f"{in_topic} → {out_topic}（只轉算進去的框：{self.counted_only}）")

        def on_boxes(self, msg):
            now = self.get_clock().now().to_msg()
            for d in to_detections(msg.data, self.counted_only):
                m = Detection()
                m.t = now
                m.received = now
                m.detector, m.label, m.source = d["detector"], d["label"], d["source"]
                m.score, m.track_id = d["score"], d["track_id"]
                m.position_valid = True
                m.position.x, m.position.y = d["x"], d["y"]
                m.floor = self.floor
                m.attrs = d["attrs"]
                self.pub.publish(m)
                self.n += 1
                if self.n == 1 or self.n % 200 == 0:
                    self.get_logger().info(f"已轉 {self.n} 筆（最近：{d['label']} {d['score']:.2f} track {d['track_id']} "
                                           f"({d['x']:.1f}, {d['y']:.1f}) {d['source']}）")

    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
