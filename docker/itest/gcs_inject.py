#!/usr/bin/env python3
"""一次注入一整批任務到閘道（/gcs/inject_task）（2026-12-15，itest loss --via-gateway）。

  python3 gcs_inject.py <requests.json>

requests.json 是 [{name, ...InjectTask.Request 的欄位...}]（position、target 寫成 {x, y, z}）。全部用同一個程序、非同步一起送
（每個任務各開一次 `ros2 service call` 要約 1 s，十幾個任務會拖成十幾秒，收斂時間量不準）。
每個任務印一行 JSON：{name, task_id, group_id, accepted, reason, t_sent, t_resp}（牆上時間，和 events.jsonl 同一個時鐘）。
閘道的容器（cbba_gcs）跑：itest 用 env.exec，已經 source ROS 與 install
"""
import json
import sys
import time

import rclpy
from geometry_msgs.msg import Point
from swarm_interfaces.srv import InjectTask


def main():
    reqs = json.load(open(sys.argv[1], encoding="utf-8"))
    rclpy.init()
    node = rclpy.create_node("itest_gcs_inject")
    cli = node.create_client(InjectTask, "/gcs/inject_task")
    if not cli.wait_for_service(timeout_sec=10.0):
        print(json.dumps({"error": "/gcs/inject_task 10 s 內沒有出現"}), flush=True)
        sys.exit(1)
    # 服務剛找到就送，請求或回覆會掉（DDS 的 reader 還沒配對好；2026-12-15 冒煙測試掉了幾個）：先轉 2 s，之後沒回的每 1 s 重送
    t_ready = time.time() + 2.0
    while time.time() < t_ready:
        rclpy.spin_once(node, timeout_sec=0.05)

    def build(r):
        req = InjectTask.Request()
        for k, v in r.items():
            if k == "name":
                continue
            if k in ("position", "target"):
                setattr(req, k, Point(x=float(v.get("x", 0.0)), y=float(v.get("y", 0.0)), z=float(v.get("z", 0.0))))
            else:
                setattr(req, k, v)
        return req
    pending = [[r.get("name", ""), time.time(), cli.call_async(build(r)), r] for r in reqs]
    deadline = time.time() + 20.0
    done = {}
    resend_at = time.time() + 1.0
    while len(done) < len(pending) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        for i, (_, _, fut, _) in enumerate(pending):
            if i not in done and fut.done():
                done[i] = time.time()
        if time.time() >= resend_at:     # 1 s 沒回覆的重送（同一個冪等鍵，閘道回同一個 task_id，不會重複建）
            for i, p in enumerate(pending):
                if i not in done:
                    p[2] = cli.call_async(build(p[3]))
            resend_at = time.time() + 1.0
    for i, (name, t_sent, fut, _r) in enumerate(pending):
        res = fut.result() if fut.done() else None
        print(json.dumps({"name": name, "task_id": int(res.task_id) if res else 0,
                          "group_id": int(getattr(res, "group_id", 0)) if res else 0,
                          "accepted": bool(res.accepted) if res else False,
                          "reason": str(getattr(res, "reason", "")) if res else "逾時",
                          "t_sent": t_sent, "t_resp": done.get(i)}, ensure_ascii=False), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
