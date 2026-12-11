#!/usr/bin/env python3
"""Nav2 的壓力測試（2026-12-10，實驗 E1／E2：controller_server 為什麼偶爾等不到接單）。在 sim 容器跑，只對一隻狗的 Nav2：
一直送 NavigateToPose（yard 狗的巡邏點、充電樁之間隨機挑），一半的目標走到一半就換掉（先 cancel 再送新的，和 dog_adapter
被新的步驟取代時一樣），模擬巡邏中被 CBBA 插單。每個目標記一行 CSV：送出時刻、目標、結果、error_code、花了多久。

    python3 nav2_stress.py --ns nx --duration 600 --out /path/goals.csv

結果的分類（summary 印在最後）：
  ok          走到
  canceled    自己換掉的（正常）
  fail_code0  Nav2 回失敗、沒有錯誤碼（bt_navigator 等不到 controller_server 接單時就是這個）
  fail_code   Nav2 回失敗、有錯誤碼（真的走不到）
  no_ack      bt_navigator 沒接單
"""
import argparse
import csv
import math
import random
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

# yard 的狗巡邏點與充電樁（docker/itest/config.json 的 worlds.yard.dog_patrol、dog_start），都在禁狗區、設備外
POINTS = [(-10.0, 7.5), (10.0, 7.5), (-25.0, 7.5), (-10.0, -7.5), (10.0, -7.5), (-25.0, -7.5),
          (0.0, 25.0), (25.0, 14.0), (5.0, 25.0), (-35.0, 7.5), (-35.0, -7.5), (-15.0, 25.0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="nx")
    ap.add_argument("--duration", type=float, default=600.0)
    ap.add_argument("--preempt", type=float, default=0.5, help="走到一半就換掉的比例")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    rclpy.init()
    node = Node("nav2_stress")
    client = ActionClient(node, NavigateToPose, f"/{a.ns}/navigate_to_pose")
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    if not client.wait_for_server(timeout_sec=60.0):
        print("沒有 navigate_to_pose")
        return
    counts = {}
    acks = []
    t_end = time.time() + a.duration
    last = None
    with open(a.out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_send", "x", "y", "result", "error_code", "elapsed_s", "preempt_after_s", "ack_s"])
        while time.time() < t_end:
            x, y = rng.choice([p for p in POINTS if p != last])
            last = (x, y)
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = "map"
            g.pose.header.stamp = node.get_clock().now().to_msg()
            g.pose.pose.position.x, g.pose.pose.position.y = x, y
            g.pose.pose.orientation.w = 1.0
            preempt = rng.uniform(3.0, 8.0) if rng.random() < a.preempt else None
            t0 = time.time()
            sent = client.send_goal_async(g)
            while not sent.done() and time.time() - t0 < 3.0:
                time.sleep(0.01)
            gh = sent.result() if sent.done() else None
            # 接單延遲（2026-12-11 分層 A/B）：送出到 bt_navigator 回「接受」；沒接單（3 s）記空白
            ack = time.time() - t0 if gh is not None and gh.accepted else None
            if ack is not None:
                acks.append(ack)
            if gh is None or not gh.accepted:
                res, code = "no_ack", ""
            else:
                fut = gh.get_result_async()
                res, code = None, ""
                while not fut.done():
                    if preempt is not None and time.time() - t0 > preempt:
                        gh.cancel_goal_async()             # 換目標：先取消（dog_adapter 被取代時也是先 cancel 再送）
                        t1 = time.time()
                        while not fut.done() and time.time() - t1 < 3.0:
                            time.sleep(0.01)
                        res = "canceled"
                        break
                    if time.time() - t0 > 120.0:
                        gh.cancel_goal_async()
                        res = "timeout"
                        break
                    time.sleep(0.02)
                if res is None:
                    r = fut.result()
                    if r.status == GoalStatus.STATUS_SUCCEEDED:
                        res = "ok"
                    elif r.status == GoalStatus.STATUS_CANCELED:
                        res = "canceled"
                    else:
                        code = r.result.error_code
                        res = "fail_code0" if code == 0 else "fail_code"
            el = time.time() - t0
            counts[res] = counts.get(res, 0) + 1
            w.writerow([f"{t0:.2f}", x, y, res, code, f"{el:.2f}", "" if preempt is None else f"{preempt:.1f}",
                        "" if ack is None else f"{ack:.3f}"])
            fh.flush()
            if res.startswith("fail"):
                print(f"{time.strftime('%H:%M:%S')} 目標 ({x:g}, {y:g}) {res} code={code} 花了 {el:.1f} s", flush=True)
            time.sleep(0.3)
    total = sum(counts.values())
    acks.sort()
    ack_txt = (f"；接單延遲 p50 {acks[len(acks) // 2]:.3f} s、p95 {acks[min(len(acks) - 1, int(0.95 * len(acks)))]:.3f} s、"
               f"最大 {acks[-1]:.3f} s") if acks else ""
    print("SUMMARY 目標 %d 個：%s%s" % (total, "、".join(f"{k} {v}" for k, v in sorted(counts.items())), ack_txt), flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
