#!/usr/bin/env python3
"""影像訂閱端的量測（2026-12-11，分層 A/B 測試；在 uav 容器跑，和 fire_detector_node 同一個容器）。

訂閱 /<ns>/camera/image_raw，每 --period 秒寫一行 CSV：
  t_wall, frames, hz, mb_s, lat_p50, lat_p95, lat_max, gap_max, width, height, encoding
  lat_*：收到的模擬時間（/clock）− 影像的 header.stamp（Gazebo 的模擬時間，ros_gz_bridge 照抄），秒
  gap_max：這段時間裡兩張影像之間最長的間隔（牆上時間，秒）
--qos sensor：和 fire_detector_node 一樣（SensorDataQoS：BEST_EFFORT、KEEP_LAST 5）；keep1：BEST_EFFORT、KEEP_LAST 1
注意：探針本身是另一個訂閱者，sim 會多送一份影像到這個容器（分層腳本裡和 fire_detector 一起停、一起開）。

    python3 image_probe.py --ns uav1 --out /path/probe_uav1.csv
"""
import argparse
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image


def pct(v, q):
    if not v:
        return float("nan")
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))]


class Probe(Node):
    def __init__(self, a):
        super().__init__(f"{a.ns}_image_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
        qos = qos_profile_sensor_data if a.qos == "sensor" else \
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, f"/{a.ns}/camera/image_raw", self.on_image, qos)
        self.fh = open(a.out, "w")
        self.fh.write("t_wall,frames,hz,mb_s,lat_p50,lat_p95,lat_max,gap_max,width,height,encoding\n")
        self.fh.flush()
        self.reset()
        self.last_rx = None
        self.shape = ("", "", "")
        self.create_timer(a.period, self.flush, clock=Clock(clock_type=ClockType.STEADY_TIME))   # 牆上時間的 timer（模擬時間停住時照樣寫）

    def reset(self):
        self.t0 = time.time()
        self.n, self.bytes, self.lat, self.gap = 0, 0, [], 0.0

    def on_image(self, m):
        now = time.time()
        if self.last_rx is not None:
            self.gap = max(self.gap, now - self.last_rx)
        self.last_rx = now
        self.n += 1
        self.bytes += len(m.data)
        sim = self.get_clock().now().nanoseconds * 1e-9
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if sim > 0 and stamp > 0:
            self.lat.append(sim - stamp)
        self.shape = (m.width, m.height, m.encoding)

    def flush(self):
        dt = max(time.time() - self.t0, 1e-3)
        # 這段時間一張都沒收到：gap 用離上一張多久（還沒收過就空白）
        gap = self.gap if self.n else (time.time() - self.last_rx if self.last_rx else float("nan"))
        self.fh.write(f"{time.time():.2f},{self.n},{self.n / dt:.2f},{self.bytes / dt / 1e6:.3f},"
                      f"{pct(self.lat, 0.5):.3f},{pct(self.lat, 0.95):.3f},{max(self.lat) if self.lat else float('nan'):.3f},"
                      f"{gap:.3f},{self.shape[0]},{self.shape[1]},{self.shape[2]}\n")
        self.fh.flush()
        self.reset()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--period", type=float, default=10.0)
    ap.add_argument("--qos", choices=["sensor", "keep1"], default="sensor")
    a = ap.parse_args()
    rclpy.init()
    node = Probe(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
