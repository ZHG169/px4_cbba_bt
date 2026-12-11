#!/usr/bin/env python3
"""狗的身體（2026-10-27）：用 Gazebo 的方塊代替 V60＋Nav2＋雲台，讓伯宇的狗 BT（task_manager）照原樣跑。
和 fake_dog.py 不同：這裡**沒有 BT 的邏輯**（current_task、task_result、robot_state、manual_override 都由 task_manager 處理），
只提供它要的三樣東西。在 sim 容器執行（要能呼叫 Gazebo 的服務；DDS 和狗容器的 task_manager 互通）。身體是狗在「現實世界」的機體
（物理、感測器），和 Gazebo 一樣屬於世界；狗的電腦上的 Nav2、BT 在狗自己的容器（2026-12-11，docs/sim_architecture_plan.md）。

  NavigateToPose action  /<ns>/navigate_to_pose（task_manager 的 nav_action）：收到目標就走過去（--speed，平地、不繞設備；
                         2026-11-23 起 yard 場景繞開狗的禁入區，和 itest 的假身體同一套 zone_path.py；--no-zones 照舊直線），
                         0.2 m 內回成功；cancel 立刻停下回 CANCELED；新目標蓋掉舊的（舊的回 ABORTED）
  PtzInspect action      /<ns>/ptz_inspect（ptz_action）：等 --ptz-sec 秒回 OK（不拍照、image_paths 空的）；cancel 回 CANCELLED
  TF                     map → <ns>/base_link，20 Hz（task_manager 用 TF 讀位置、發 robot_state，base_frame 要設成 <ns>/base_link）
  Gazebo                 橘色方塊（和 fake_dog.py 同一個），每 0.1 s set_pose

只驗證流程與 BT（中斷、回報、平板接管、急停）；Nav2 的規劃、繞障礙、走路的時間不在這裡（見 docs/nav2_integration_plan.md）。

--nav2（2026-11-29，B 模式，docs/dog_nav2_b_mode.md）：導航交給真的 Nav2（docker/dog/nav2_dog.launch.py，2026-12-11 起在狗自己的容器；cmd_vel、odom、TF、模擬光達跨容器），
這裡只當身體——不提供 NavigateToPose，改訂 /<ns>/cmd_vel（Twist，base 座標：vx、vy、wz）積分成位置（速度上限 --speed、
0.5 s 沒有指令就停），發 /<ns>/odom 與 TF map → <ns>/odom（恆等，沒有定位誤差）→ <ns>/base_link；雲台照舊是假的
--others（2026-12-03，B 模式）：別隻狗的 /<ns>/odom → 模擬光達 /<ns>/others_scan（LaserScan，<ns>/base_link、720 束、--scan-range），
別隻狗是半徑 --other-radius 的圓、其他方向回 inf；Nav2 的 others_layer（ObstacleLayer）吃它 → 狗看得到彼此、會繞開
（伯宇 v60_sim 的 others_cloud.py 同一個想法：靜態障礙都在地圖裡，只有別隻狗會動；我們的 Nav2 沒有 STVL，用 LaserScan 才清得掉舊的位置）。
--persons（2026-12-03）：狗前方相機看到人——讀 itest 的 world_now.json（persons），人在身體朝向 ±fov/2、--person-range 內就每 1/--person-hz
秒發 Detection 到 /<ns>/detection（person_yolo_v1、source robot_camera:<ns>/front_cam、track_id 2000＋人的追蹤編號；狗的 cbba_node 轉閘道）。
視角、距離照 V60 的相機（legged_stack 的 camera.xacro：水平 1.50 rad ≈ 86°、640 px；看人取 10 m）。只看角度與距離、不算遮蔽
用法：python3 fake_nav_body.py --world demo_site --ns v60 --start -4 0 [--speed 1.5] [--ptz-sec 5]
要 source ros2_ws/install 和 dog_ws/install（task_manager_interfaces 的 PtzInspect，docker/scripts/dog_bt.sh build 產生）。
"""
import argparse
import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from task_manager_interfaces.action import PtzInspect
from tf2_msgs.msg import TFMessage

from zone_path import load_blocks, plan_path   # 同一個資料夾（docker/scripts）

try:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node as GzNode
except ImportError:   # 沒有 Gazebo 的 python（不在 sim 容器）：只跑 ROS 的部分
    GzNode = None

BOX_SDF = """<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>
<link name="body"><visual name="v"><geometry><box><size>0.9 0.45 0.5</size></box></geometry>
<material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material></visual></link></model></sdf>"""

REACH = 0.2   # 到達的距離（m）


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FakeNavBody(Node):
    def __init__(self, args):
        super().__init__(f"{args.ns}_fake_body")
        self.args = args
        self.lock = threading.Lock()
        self.x, self.y = args.start
        self.yaw = 0.0
        self.target = None        # (x, y, yaw)：目前的導航目標；None = 停著
        self.path = []            # 繞開禁入區的中途點（最後一個是目標）
        # 禁入區是 yard 的（site-config/yard）：別的場景不用
        self.blocks = [] if args.no_zones or args.world != "yard" else load_blocks().get("dog", [])
        self.nav_seq = 0          # 每個新目標 + 1，舊的 execute 看到不一樣就結束（被新目標蓋掉）
        self.frame = f"{args.ns}/base_link"
        cb = ReentrantCallbackGroup()
        ns = "/" + args.ns
        self.odom_frame = f"{args.ns}/odom"
        self.cmd = (0.0, 0.0, 0.0)   # --nav2：最後一個 cmd_vel（base 座標 vx、vy、wz）
        self.cmd_t = 0.0
        if args.nav2:
            self.create_subscription(Twist, ns + "/cmd_vel", self.on_cmd, 10)
            self.odom_pub = self.create_publisher(Odometry, ns + "/odom", 10)
        # 模擬光達：別隻狗的位置（2026-12-03）
        self.others = {}          # ns → (x, y, 收到的時刻)
        for o in [o for o in (args.others or "").split(",") if o and o != args.ns]:
            self.create_subscription(Odometry, f"/{o}/odom",
                                     lambda m, o=o: self.others.__setitem__(o, (m.pose.pose.position.x, m.pose.pose.position.y,
                                                                               time.time())), 10)
        if args.others and args.nav2:   # 別隻狗的 /odom 只有 B 模式的身體發
            self.scan_pub = self.create_publisher(LaserScan, ns + "/others_scan", qos_profile_sensor_data)
            self.create_timer(0.1, self.publish_scan, callback_group=MutuallyExclusiveCallbackGroup())
        # 前方相機看人（2026-12-03）
        self.person_seen = set()
        self.person_seq = 0
        if args.persons:
            from swarm_interfaces.msg import Detection   # 要 source ros2_ws/install
            self.Detection = Detection
            self.det_pub = self.create_publisher(Detection, ns + "/detection",
                                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
            self.create_timer(1.0 / args.person_hz, self.watch_persons, callback_group=MutuallyExclusiveCallbackGroup())
        # 假 Nav2：只有不是 B 模式時才開（2026-12-10：這個 else 原本接在 `if args.persons` 底下——B 模式又沒給 --persons 時，
        # 身體也開了 navigate_to_pose，和真的 Nav2 搶同一個名字。itest 一定給 --persons 所以沒踩到，nav2exp.sh 踩到）
        if not args.nav2:
            self.nav = ActionServer(self, NavigateToPose, ns + "/navigate_to_pose", execute_callback=self.nav_execute,
                                    goal_callback=lambda _: GoalResponse.ACCEPT,
                                    cancel_callback=self.on_cancel, callback_group=cb)
        self.ptz = ActionServer(self, PtzInspect, ns + "/ptz_inspect", execute_callback=self.ptz_execute,
                                goal_callback=lambda _: GoalResponse.ACCEPT,
                                cancel_callback=self.on_cancel, callback_group=cb)
        self.tf_pub = self.create_publisher(TFMessage, "/tf", 100)
        # 發 TF 自己一個 callback group（2026-11-29）：和 step 同一組時，step 等 Gazebo 的 set_pose，TF 跟著停，
        # Nav2 報「Transform data too old」、v60_1 的巡檢點全部 NAV_FAILED(102)（20261129_153000_demo）
        self.create_timer(0.1, self.step, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.05, self.publish_tf, callback_group=MutuallyExclusiveCallbackGroup())
        if args.nav2:   # map → <ns>/odom 恆等、不會變 → /tf_static 發一次（不會變舊）
            self.tf_static_pub = self.create_publisher(
                TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            m = TransformStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = "map"
            m.child_frame_id = self.odom_frame
            m.transform.rotation.w = 1.0
            self.tf_static_pub.publish(TFMessage(transforms=[m]))
        # Gazebo 的方塊：自己的執行緒、5 Hz（set_pose 是同步呼叫，Gazebo 忙時會等；不要卡住積分與 TF）
        self.model_dirty = threading.Event()
        threading.Thread(target=self.model_loop, daemon=True).start()
        self.gz = None
        if GzNode is not None and args.world:
            self.gz = GzNode()
            self.spawn()
        self.get_logger().info(f"狗的身體（方塊）：" + (f"{ns}/cmd_vel（Nav2 開車）、{ns}/odom" if args.nav2 else
                                                     f"{ns}/navigate_to_pose") + f"、{ns}/ptz_inspect、TF map → {self.frame}，"
                               f"起點 ({self.x:.1f}, {self.y:.1f})，{args.speed:.1f} m/s，雲台 {args.ptz_sec:.0f} s" +
                               ("" if self.gz else "（沒有 Gazebo 替身）"))

    # ---------------------------------------------------------- Gazebo
    def spawn(self):
        req = EntityFactory()
        req.sdf = BOX_SDF.format(name=self.args.model)
        req.name = self.args.model
        req.allow_renaming = False
        req.pose.position.x, req.pose.position.y, req.pose.position.z = self.x, self.y, 0.25
        ok, rep = self.gz.request(f"/world/{self.args.world}/create", req, EntityFactory, Boolean, 3000)
        if not (ok and rep.data):
            self.get_logger().warn("Gazebo 替身沒有生成（可能已經有了）")

    def move_model(self):
        if self.gz is None:
            return
        req = Pose()
        req.name = self.args.model
        req.position.x, req.position.y, req.position.z = self.x, self.y, 0.25
        req.orientation.z, req.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.model_req = req
        self.model_dirty.set()

    def model_loop(self):
        """把最新的位置送給 Gazebo（5 Hz，只送最新的一筆）"""
        while rclpy.ok():
            if self.model_dirty.wait(1.0):
                self.model_dirty.clear()
                self.gz.request(f"/world/{self.args.world}/set_pose", self.model_req, Pose, Boolean, 200)
            time.sleep(0.2)

    # ---------------------------------------------------------- 身體
    def on_cmd(self, msg):
        with self.lock:
            self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.cmd_t = time.time()

    def step(self):
        dt = 0.1
        if self.args.nav2:   # Nav2 開車：積分 cmd_vel（base 座標），超過 --speed 等比例縮小；0.5 s 沒指令就停
            with self.lock:
                vx, vy, wz = self.cmd if time.time() - self.cmd_t < 0.5 else (0.0, 0.0, 0.0)
                v = math.hypot(vx, vy)
                if v > self.args.speed:
                    vx, vy = vx * self.args.speed / v, vy * self.args.speed / v
                c, sn = math.cos(self.yaw), math.sin(self.yaw)
                self.x += (vx * c - vy * sn) * dt
                self.y += (vx * sn + vy * c) * dt
                self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
                odom = Odometry()
                odom.header.stamp = self.get_clock().now().to_msg()
                odom.header.frame_id = self.odom_frame
                odom.child_frame_id = self.frame
                odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
                odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
                odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = vx, vy, wz
            self.odom_pub.publish(odom)
            self.move_model()
            return
        with self.lock:
            if self.target is not None:
                tx, ty, tyaw = self.target
                while len(self.path) > 1 and math.hypot(self.path[0][0] - self.x, self.path[0][1] - self.y) <= REACH:
                    self.path.pop(0)     # 到了中途點：往下一個
                if self.path:
                    tx, ty = self.path[0]
                dx, dy = tx - self.x, ty - self.y
                d = math.hypot(dx, dy)
                if d > REACH:
                    s = min(self.args.speed * dt, d)
                    self.x += dx / d * s
                    self.y += dy / d * s
                    self.yaw = math.atan2(dy, dx)
                else:
                    self.yaw = tyaw      # 到了轉向目標的方向（task_manager 的外部點面向目標）
        self.move_model()

    def publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame if self.args.nav2 else "map"
        t.child_frame_id = self.frame
        with self.lock:
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.tf_pub.publish(TFMessage(transforms=[t]))   # --nav2 的 map → <ns>/odom 在 /tf_static（建構時發一次）

    # ---------------------------------------------------------- 感測（2026-12-03）
    def publish_scan(self):
        """別隻狗 → LaserScan（base 座標）：每一束和每個圓求最近交點；沒有交點回 inf（inf_is_valid：Nav2 沿這束清到 raytrace 距離）"""
        n, rmax, r = 720, self.args.scan_range, self.args.other_radius
        with self.lock:
            x0, y0, yaw = self.x, self.y, self.yaw
        now = time.time()
        circles = [(ox - x0, oy - y0) for ox, oy, t in self.others.values() if now - t < 1.0]
        ranges = [math.inf] * n
        for k in range(n):
            a = yaw - math.pi + 2 * math.pi * k / n
            ux, uy = math.cos(a), math.sin(a)
            for cx, cy in circles:
                b = cx * ux + cy * uy               # 圓心在這束上的投影
                h2 = cx * cx + cy * cy - b * b      # 圓心到這束的距離平方
                if b <= 0 or h2 > r * r:
                    continue
                d = b - math.sqrt(r * r - h2)
                if 0.05 < d < min(ranges[k], rmax):
                    ranges[k] = d
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame
        m.angle_min, m.angle_max = -math.pi, math.pi - 2 * math.pi / n
        m.angle_increment = 2 * math.pi / n
        m.range_min, m.range_max = 0.05, rmax
        m.ranges = ranges
        self.scan_pub.publish(m)

    def watch_persons(self):
        try:
            with open(self.args.persons, encoding="utf-8") as f:
                doc = json.load(f)
        except (OSError, ValueError):
            return
        persons = doc.get("persons", []) if isinstance(doc, dict) else []
        with self.lock:
            x0, y0, yaw = self.x, self.y, self.yaw
        half = math.radians(self.args.person_fov) / 2
        for p in persons:
            dx, dy = p["x"] - x0, p["y"] - y0
            d = math.hypot(dx, dy)
            off = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
            if d > self.args.person_range or abs(off) > half:
                continue
            now = time.time()
            self.person_seq += 1
            det = self.Detection()
            det.t.sec, det.t.nanosec = int(now), int((now % 1) * 1e9)
            det.detector = "person_yolo_v1"
            det.source = f"robot_camera:{self.args.ns}/front_cam"
            det.label = "person"
            det.score = 0.9
            det.track_id = 2000 + int(p.get("track", 0))
            det.position_valid = True
            det.position.x, det.position.y = float(p["x"]), float(p["y"])
            det.attrs = json.dumps({"sim": "fake_nav_body", "name": p.get("name", "")})
            self.det_pub.publish(det)
            if p.get("name") not in self.person_seen:
                self.person_seen.add(p.get("name"))
                self.get_logger().info(f"前方相機看到 {p.get('name')}（{p['x']:.1f}, {p['y']:.1f}），距離 {d:.1f} m、"
                                       f"偏 {math.degrees(off):.0f}°，機上編號 {det.track_id}")

    # ---------------------------------------------------------- action
    def on_cancel(self, _goal):
        self.get_logger().info(f"收到 cancel（{time.time():.3f}）")   # 對照 task_manager 的「★ halt → cancel」
        return CancelResponse.ACCEPT

    def nav_execute(self, gh):
        p = gh.request.pose.pose
        with self.lock:
            self.nav_seq += 1
            my = self.nav_seq
            self.target = (p.position.x, p.position.y, yaw_of(p.orientation))
            self.path = plan_path((self.x, self.y), (p.position.x, p.position.y), self.blocks)
            d0 = math.hypot(p.position.x - self.x, p.position.y - self.y)
        self.get_logger().info(f"導航 #{my}：往 ({p.position.x:.1f}, {p.position.y:.1f})，直線 {d0:.1f} m" +
                               (f"，繞開禁入區經過 {len(self.path) - 1} 個點" if len(self.path) > 1 else ""))
        result = NavigateToPose.Result()
        last_fb = 0.0
        while rclpy.ok():
            with self.lock:
                superseded = self.nav_seq != my
                d = math.hypot(self.target[0] - self.x, self.target[1] - self.y) if self.target else 0.0
                if gh.is_cancel_requested and not superseded:
                    self.target = None
            if superseded:               # 新目標蓋掉（Nav2 也是讓舊的結束）
                result.error_msg = "preempted by a new goal"
                gh.abort()
                return result
            if gh.is_cancel_requested:
                self.get_logger().info(f"導航 #{my} 取消：停在 ({self.x:.1f}, {self.y:.1f})")
                gh.canceled()
                return result
            if d <= REACH:
                with self.lock:
                    self.target = None
                self.get_logger().info(f"導航 #{my} 到達")
                gh.succeed()
                return result
            now = time.monotonic()
            if now - last_fb >= 0.5:
                fb = NavigateToPose.Feedback()
                fb.distance_remaining = float(d)
                gh.publish_feedback(fb)
                last_fb = now
            time.sleep(0.05)
        gh.abort()
        return result

    def ptz_execute(self, gh):
        g = gh.request
        wait = self.args.ptz_sec if g.timeout <= 0.0 else min(self.args.ptz_sec, float(g.timeout))
        self.get_logger().info(f"雲台：看 ({g.target.point.x:.1f}, {g.target.point.y:.1f})，{wait:.0f} s")
        result = PtzInspect.Result()
        end = time.monotonic() + wait
        while rclpy.ok() and time.monotonic() < end:
            if gh.is_cancel_requested:
                result.error_code = PtzInspect.Result.CANCELLED
                gh.canceled()
                return result
            time.sleep(0.05)
        result.error_code = PtzInspect.Result.OK
        self.get_logger().info("雲台：完成")
        gh.succeed()
        return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="v60")
    ap.add_argument("--start", type=float, nargs=2, default=[-4.0, 0.0])
    ap.add_argument("--speed", type=float, default=1.5, help="和狗的 cbba_node 的 cruise_speed 一致")
    ap.add_argument("--no-zones", action="store_true", help="不繞禁入區（照舊直線走）")
    ap.add_argument("--ptz-sec", type=float, default=5.0, help="雲台檢查（到點後的處置）要幾秒")
    ap.add_argument("--world", default="", help="Gazebo 世界名稱（空的 = 不放替身）")
    ap.add_argument("--model", default="v60_standin")
    ap.add_argument("--nav2", action="store_true", help="B 模式：導航交給真的 Nav2，這裡只積分 cmd_vel（2026-11-29）")
    ap.add_argument("--others", default="", help="別隻狗的 ns（逗號分隔）：發模擬光達 /<ns>/others_scan（2026-12-03）")
    ap.add_argument("--scan-range", type=float, default=8.0)
    ap.add_argument("--other-radius", type=float, default=0.45, help="別隻狗的機身半徑（m）")
    ap.add_argument("--persons", default="", help="itest 的 world_now.json：前方相機看人（2026-12-03）；空的 = 不看")
    ap.add_argument("--person-range", type=float, default=10.0)
    ap.add_argument("--person-fov", type=float, default=86.0, help="水平視角（度，V60 相機 1.50 rad）")
    ap.add_argument("--person-hz", type=float, default=2.0)
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = FakeNavBody(args)
    ex = MultiThreadedExecutor(num_threads=4)   # 兩個 action 的 execute 會一直跑，要多執行緒
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
