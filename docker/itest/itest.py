#!/usr/bin/env python3
"""整合測試：只看話題和網路，不看 log，換成別人寫的 CBBA Node／BT 也能用（介面寫在 config.json）。

  python3 docker/itest/itest.py comm     CBBA 之間的通訊（不開 PX4、BT）：每台在自己的容器啟動 CBBA Node，
                                         位置用假的 robot_state，測分配、完成、失敗交回、停止送狀態、節點停止、
                                         重開機、掉包 30%、斷網（C8 只有建立者知道、C9 100% 斷網後各自完成與恢復、
                                         C10 網路分區：兩群互相聽不到，2026-12-11）
  python3 docker/itest/itest.py uav      UAV 整串（PX4 SITL＋Gazebo＋CBBA Node＋BT）：起飛、單一任務、火警、
                                         誘餌、三台分配與避碰、PX4 斷線接手
  python3 docker/itest/itest.py demo     展示：demo_site 開 Gazebo 畫面（錄成 gazebo.mp4），全部起飛後才開始 CBBA，3 個固定任務；出發後火點出現在某台的
                                         航線上，飛行途中發現、發布地面任務（給 V60，先不開狗）、繼續飛；結束後畫俯視動畫
                                         demo.mp4（要主機的 ffmpeg）。
                                         --seed N 重現同一個情境、--speed 3（m/s，預設；2026-10-23 改成 0.5、10-24 改回 3，CBF 參數照速度自動算）、--hold 10、--no-record
  python3 docker/itest/itest.py loss     第 5 週弱網量測（不開 PX4、BT）：掉包梯度 0／10／30／50／70%（延遲 50±30 ms），
                                         每個掉包率試驗 N 次、每次建立 9 個任務（多源插單，每台身邊 3 個），記錄
                                         A 送達（每台知道幾個任務）、B 分配（每台分到幾個、和理論比）、收斂時間、
                                         5 s 內收斂率、重複認領、完成後撤下的時間、mesh 頻寬（trials.csv、levels.csv）

在主機執行（要能用 docker），容器要先用 docker/start.sh 開好、套件要先編譯好。
  --config 檔案       換成別的設定（預設同目錄的 config.json）
  --only C1,C3        只跑指定的項目（前置步驟照跑）
  --kill-existing     容器裡已經有在跑的節點、PX4、Gazebo 時先關掉（預設會停下來，避免打斷你正在做的事）
  --levels 0,10,30    loss：要測的掉包率（%）；--trials 20 每個掉包率試驗幾次；--delay 50 --jitter 30（ms）；
                      --tasks 9 每次試驗的任務數（理論上每台分到 tasks／台數 個）
  --node-param K=V    每台 cbba_node 多加的參數，可以給多次（例如 resend_gap=0.5、completion_retry=0.5）；
                      comm、loss，2026-12-13 起 uav、demo 也套（閘道、無人機、狗；簽章、時鐘偏差的補測）

結果：每一項 PASS／FAIL／INFO，寫到 docker/itest/out/<時間>/report.md（各節點的輸出也在那個目錄）。
"""
import argparse
import bisect
import glob
import json
import math
import os
import random
import re
import select
import shlex
import shutil
import subprocess
import sys
import threading
import time

import yaml   # /gcs/incidents 的 echo（itest group，L5＋L6 C 批）

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dog_patrol  # noqa: E402  狗巡檢點的進度（2026-11-07）

# ===========================================================================
# yard 的區域（site-config/yard/zones.geojson；2026-11-19，itest group 的安全錨點與注入前檢查）
# ===========================================================================
SITE_ZONES = os.path.join(HERE, "..", "..", "site-config", "yard", "zones.geojson")
PLATFORM_NAME = {1: "uav", 2: "quadruped"}


def load_zones(path=SITE_ZONES):
    """[(id, no_entry 平台名稱的 set, 多邊形 [(x, y), …])]；讀不到時空清單"""
    try:
        with open(path) as f:
            doc = json.load(f)
    except (OSError, ValueError):
        return []
    out = []
    for feat in doc.get("features", []):
        prop = feat.get("properties", {})
        ring = feat.get("geometry", {}).get("coordinates", [[]])[0]
        out.append((prop.get("id", ""), set(prop.get("no_entry", [])), [(float(p[0]), float(p[1])) for p in ring]))
    return out


def in_polygon(x, y, poly):
    inside = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def forbidden_zone(zones, x, y, platform):
    """(x, y) 落在這個平台（1 uav、2 quadruped）不能進的區域 → 區域 id；沒有 → None。平台 0（不限）不檢查"""
    name = PLATFORM_NAME.get(platform)
    if name is None:
        return None
    for zid, no_entry, poly in zones:
        if name in no_entry and in_polygon(x, y, poly):
            return zid
    return None


def safe_anchor(zones, x, y, platform, step=0.5, reach=20.0, margin=0.5):
    """離 (x, y) 最近、這個平台可以進的點（由內往外繞圈找）；本來就可以 → 原點。
    找到的點再往外推 margin（2026-11-23：原本會停在禁區的邊線上，itest 判在區外、閘道判在區內，G6 被拒絕）"""
    if forbidden_zone(zones, x, y, platform) is None:
        return x, y
    r = step
    while r <= reach:
        n = max(8, int(2 * math.pi * r / step))
        for k in range(n):
            a = 2 * math.pi * k / n
            cx, cy = x + r * math.cos(a), y + r * math.sin(a)
            ox, oy = x + (r + margin) * math.cos(a), y + (r + margin) * math.sin(a)
            if forbidden_zone(zones, cx, cy, platform) is None and forbidden_zone(zones, ox, oy, platform) is None:
                return round(ox, 2), round(oy, 2)
        r += step
    return x, y


# =============================================================================
# 設定、容器
# =============================================================================
def load_equipment(path, skip=(), cover=()):
    """場景的設備（2026-11-05，隨機挑點考慮設備）：讀 <場景>_env.sdf.inc 每個 model 的位置、box／cylinder 大小。
    回傳 (設備, 遮蔽)：設備 = [dict(name, x, y, hx, hy | r, top)]，名稱開頭在 skip 的不算（圍牆、起降板…）；
    遮蔽 = cover 的 model（例如鋼構棚頂：底下的點下視相機看不到），只用來排除"""
    text = open(path, encoding="utf-8").read()
    equip, covers = [], []
    for m in re.finditer(r'<model name="([^"]+)">(.*?)</model>', text, re.S):
        name, body = m.group(1), m.group(2)
        pose = re.search(r"<pose>([^<]+)</pose>", body)
        if not pose:
            continue
        x, y, z = (float(v) for v in pose.group(1).split()[:3])
        e = dict(name=name, x=x, y=y)
        box = re.search(r"<box>\s*<size>([^<]+)</size>", body)
        cyl = re.search(r"<cylinder>\s*<radius>([^<]+)</radius>\s*<length>([^<]+)</length>", body)
        if box:
            sx, sy, sz = (float(v) for v in box.group(1).split())
            e.update(hx=sx / 2, hy=sy / 2, top=z + sz / 2, h=sz)
        elif cyl:
            e.update(r=float(cyl.group(1)), top=z + float(cyl.group(2)) / 2, h=float(cyl.group(2)))
        else:
            continue
        if any(name.startswith(c) for c in cover):
            covers.append(e)
        elif not any(name.startswith(k) for k in skip):
            equip.append(e)
    return equip, covers


def seg_dist(px, py, a, b):
    """點 (px, py) 到線段 a–b 的距離"""
    (ax, ay), (bx, by) = a, b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    k = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + k * dx), py - (ay + k * dy))


def in_footprint(e, x, y, margin=0.0):
    """(x, y) 在設備 e 的投影範圍（往外 margin m；margin 負數 = 往內縮）裡"""
    if "r" in e:
        return math.hypot(x - e["x"], y - e["y"]) <= e["r"] + margin
    return abs(x - e["x"]) <= e["hx"] + margin and abs(y - e["y"]) <= e["hy"] + margin


def cbf_speed_args(speed, safe_radius=1.0, max_accel=1.5):
    """巡航速度改了時，避碰跟著要改的參數（yaml 是照 0.5 m/s 定的，≤ 0.6 m/s 不給）。
    2026-10-24 起預設二階 CBF（cbf.second_order：CBF 管加速度、h 用剎車距離），剎車由 CBF 自己處理，
    guard_radius、γ、emergency_speed 不用跟著改（一階時 3 m/s 要 guard 4 m，起降板上三台互相減速）：
      miss_clearance  safe_radius + 0.5 + 0.2 V：讓的那台繞到預計最近距離這麼遠（3 m/s → 2.1 m；一階時是 4.5 m，繞太大）
      yield_exit      miss_clearance + 0.5 m"""
    if speed <= 0.6:
        return ""
    miss = safe_radius + 0.5 + 0.2 * speed
    return f"-p cbf.miss_clearance:={miss:.1f} -p cbf.yield_exit:={miss + 0.5:.1f}"


class Env:
    def __init__(self, cfg_path):
        with open(cfg_path, encoding="utf-8") as f:
            self.cfg = json.load(f)
        self.cfg_path = os.path.abspath(cfg_path)
        p = self.cfg["paths"]
        self.host_repo = os.path.normpath(os.path.join(os.path.dirname(self.cfg_path), p["host_repo"]))
        self.repo = p["container_repo"]
        self.ids = self.cfg["vehicles"]["ids"]
        self.spawn_origin = tuple(self.cfg["vehicles"].get("spawn_origin", [0.0, 0.0]))
        self.bat_drain = None      # 模擬電池續航（s）；None = 腳本預設 900 s
        self.uav_ids = list(self.ids)
        self.dogs = {}             # comm、loss 的狗（--dogs N，2026-11-09）：機號 → config 的 comm.dogs 那一筆

    def add_dogs(self, n):
        """comm、loss 加 n 隻狗（2026-11-09，第 5 週「空地」CBBA）：每隻狗在自己的容器 cbba_dogK（docker/.env 的
        DOG_COUNT）跑 cbba_node（agent_type UGV），有自己的 mesh 網卡，空地之間每條連線都經過 tc。
        加進 self.ids（機號 50、51…），容器、namespace、tc、頻寬都照機號對應；self.uav_ids 只有無人機"""
        units = (self.cfg["comm"].get("dogs") or [])[:n]
        if len(units) < n:
            raise SystemExit(f"--dogs {n}：config 的 comm.dogs 只有 {len(units)} 隻")
        self.dogs = {u["id"]: u for u in units}
        self.ids = self.uav_ids + [u["id"] for u in units]

    def is_dog(self, vid):
        return vid in self.dogs

    def dog_containers(self):
        """demo 的狗跑 cbba_node、BT 的容器（去重複）：dog.units 每隻的 container（2026-11-09 起 cbba_dogK，自己的
        mesh 網卡），沒寫時用 dog.container（原本借 uav1）"""
        dog = self.cfg.get("dog") or {}
        units = dog.get("units") or []
        return list(dict.fromkeys([u.get("container") or dog.get("container") for u in units] or
                                  ([dog["container"]] if dog.get("container") else [])))

    def dog_container(self, unit):
        dog = self.cfg.get("dog") or {}
        return unit.get("container") or dog.get("container")

    def node_pattern(self, vid):
        """pkill／pgrep 這台 cbba_node 用的樣式（狗的節點名稱是 <ns>_cbba_node）"""
        if self.is_dog(vid):
            return self.cfg["comm"]["dog_stop_pattern"].format(id=vid, ns=self.ns(vid))
        return self.cfg["comm"]["stop_pattern"].format(id=vid)

    def name(self, vid):
        """報告、log、圖上的名稱：uav1、dog1（狗照機號排序叫 dog1～dogN，和 2D 動畫、容器 cbba_dogK 一致，2026-11-09
        使用者：不用機號 dog50）"""
        if self.is_dog(vid):
            return f"dog{sorted(self.dogs).index(vid) + 1}"
        return f"uav{vid}"

    def apply_world(self, name):
        """demo 換場景（--world，2026-10-24）：config 的 worlds.<場景> 蓋掉 demo 的同名欄位、巡檢高度、出生原點、
        假狗的出生點。沒列在 worlds 的場景（demo_site、fire_site…）照 config 原本的值"""
        self.cfg["demo"]["world"] = name
        w = self.cfg.get("worlds", {}).get(name, {})
        self.cfg["demo"].update(w.get("demo", {}))
        if "altitude" in w:
            self.cfg["uav"]["altitude"] = w["altitude"]
        if "spawn_origin" in w:
            self.spawn_origin = tuple(w["spawn_origin"])
        if "spawn_spacing" in w:
            self.cfg["vehicles"]["spawn_spacing"] = w["spawn_spacing"]
        if "spawn_offsets" in w:     # 每台相對出生原點的偏移（2026-12-09，yard 一塊 4 × 4 m 起降板上排一直線）
            self.cfg["vehicles"]["spawn_offsets"] = w["spawn_offsets"]
        self.cbf = dict(w.get("cbf") or {})   # 場景的避碰參數（2026-12-09，yard：停機位只隔 1.5 m）
        self.bat_drain = w.get("bat_drain")
        # 8F 室內（2026-12-13）：這個場景只用這幾台無人機（其他容器閒置、不起 PX4）、預設巡航速度、無人機外觀縮小
        if "uav_ids" in w:
            self.ids = list(w["uav_ids"])
            self.uav_ids = list(w["uav_ids"])
        self.world_speed = w.get("speed")
        self.uav_visual_scale = w.get("uav_visual_scale")
        for u in (self.cfg.get("dog") or {}).get("units", []):
            if u["ns"] in w.get("dog_start", {}):
                u["start_xy"] = w["dog_start"][u["ns"]]

    def home(self, vid):
        """第 vid 台的出生點（map ENU）：出生原點 + (0, (vid − 1) × spawn_spacing)，和 px4_sitl.sh、cbba_uav.sh 一樣"""
        offs = self.cfg["vehicles"].get("spawn_offsets") or []
        if vid <= len(offs):
            return (self.spawn_origin[0] + offs[vid - 1][0], self.spawn_origin[1] + offs[vid - 1][1])
        return (self.spawn_origin[0], self.spawn_origin[1] + (vid - 1) * self.cfg["vehicles"]["spawn_spacing"])

    def spawn_env(self):
        """給 px4_sitl.sh、cbba_uav.sh 的 UAV_SPAWN_ORIGIN（兩邊要一樣，節點才換算得對）"""
        out = {"UAV_SPAWN_ORIGIN": f"{self.spawn_origin[0]:g},{self.spawn_origin[1]:g}",
               "UAV_SPAWN_SPACING": f"{self.cfg['vehicles']['spawn_spacing']:g}"}
        offs = self.cfg["vehicles"].get("spawn_offsets") or []
        if offs:
            out["UAV_SPAWN_OFFSETS"] = ";".join(f"{dx:g},{dy:g}" for dx, dy in offs)
        if self.bat_drain:
            out["SIM_BAT_DRAIN"] = f"{self.bat_drain:g}"    # px4_sitl.sh 設模擬電池、cbba_uav.sh 算能量模型，兩邊要一樣
        return out

    def site(self, cmd):
        """指令裡的 site-config/yard 換成這個場景的（2026-12-13，8F）：config 的閘道、event_manager 指令寫的是 yard"""
        world = self.cfg["demo"].get("world", "yard")
        if world != "yard" and os.path.isdir(os.path.join(self.host_repo, "site-config", world)):
            return cmd.replace("site-config/yard", f"site-config/{world}")
        return cmd

    def ns(self, vid):
        if self.is_dog(vid):
            return self.dogs[vid]["ns"]
        return self.cfg["vehicles"]["ns"].format(id=vid)

    def sim(self):
        return self.cfg["containers"]["sim"]

    def uav(self, vid):
        """這台的容器（狗：cbba_dogK，2026-11-09）"""
        if self.is_dog(vid):
            return self.dogs[vid]["container"]
        return self.cfg["containers"]["uav"].format(id=vid)

    def reg(self, cmd):
        """指令裡的註冊表路徑換成這一輪專用的副本（情境的 fleet_caps，2026-12-10）；沒有副本時照原樣"""
        reg_dir = getattr(self, "registry_dir", None)
        return cmd.replace(f"{self.repo}/registry", reg_dir) if reg_dir else cmd

    def cbba_extra(self):
        """--node-param 給 demo、uav 的每個 cbba_node（閘道、無人機、狗）多加的參數（2026-12-13：簽章、時鐘偏差的補測）"""
        return "".join(f" -p {k}:={shlex.quote(v)}" for k, v in getattr(self, "node_params", []))

    def to_container(self, host_path):
        rel = os.path.relpath(os.path.abspath(host_path), self.host_repo)
        if rel.startswith(".."):
            raise SystemExit(f"{host_path} 不在 repo 裡，容器看不到")
        return os.path.join(self.repo, rel)

    def prefix(self):
        return (f"source /opt/ros/jazzy/setup.bash; source {self.cfg['paths']['ros_setup']}; "
                f"export PATH={self.repo}/docker/scripts:$PATH; ")

    def exec(self, container, script, detach=False, log=None, env=None, check=False):
        """在容器裡用 ncrl 執行 bash script（已經 source ROS、PATH 有 docker/scripts）"""
        if log:
            # >>：同一個節點重開（itest group 的斷線、重開）時接在後面，不蓋掉重開前的出價表（2026-11-22）
            script = f"{{ {script} ; }} >> {log} 2>&1"
        cmd = ["docker", "exec"] + (["-d"] if detach else []) + ["-u", "ncrl"]
        for k, v in (env or {}).items():
            cmd += ["-e", f"{k}={v}"]
        cmd += [container, "bash", "-c", self.prefix() + script]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if check and r.returncode != 0:
            raise RuntimeError(f"{container}: {script}\n{r.stderr.strip()}")
        return r

    def pkill(self, container, pattern):
        subprocess.run(["docker", "exec", container, "pkill", "-f", pattern], capture_output=True)

    def pkill_hard(self, container, pattern, wait=3.0):
        """先 SIGTERM，wait 秒後還在就 SIGKILL（Gazebo 伺服器卡住時會不理 SIGTERM，2026-10-12 遇到：
        殘留的伺服器讓之後的 px4_sitl.sh 不開視窗、也讀不到世界）；回傳最後是否關掉"""
        self.pkill(container, pattern)
        deadline = time.time() + wait
        while time.time() < deadline:
            if not self.running(container, pattern):
                return True
            time.sleep(0.3)
        subprocess.run(["docker", "exec", container, "pkill", "-9", "-f", pattern], capture_output=True)
        time.sleep(0.5)
        return not self.running(container, pattern)

    def running(self, container, pattern):
        r = subprocess.run(["docker", "exec", container, "pgrep", "-f", pattern], capture_output=True, text=True)
        return r.returncode == 0

    def mesh_bytes(self, vid):
        """這台 mesh 網卡累計收送的位元組"""
        script = ('IF=$(ip -o -4 addr | awk -v ip="$MESH_IP" \'{split($4,a,"/"); if (a[1]==ip) print $2}\'); '
                  'IF=${IF%%@*}; awk -v i="$IF:" \'$1==i{print $2+$10}\' /proc/net/dev')
        r = subprocess.run(["docker", "exec", self.uav(vid), "bash", "-c", script], capture_output=True, text=True)
        try:
            return int(r.stdout.strip())
        except ValueError:
            return None


# gdb 批次模式：跑到結束；收到訊號（SIGSEGV 等）停下時印出當機的位置、所有執行緒的 backtrace，然後結束。
# SIGINT、SIGTERM 照常交給節點（itest 用 pkill 關節點），不讓 gdb 攔下來
GDB_PREFIX = ("gdb -q -batch -ex 'handle SIGINT SIGTERM nostop noprint pass' -ex run -ex bt "
              "-ex 'thread apply all bt' --args")


def fill(obj, values):
    """把設定裡的 "{名稱}" 換成數值（整個字串是一個佔位符時保留數值型別）"""
    if isinstance(obj, dict):
        return {k: fill(v, values) for k, v in obj.items() if not k.startswith("_")}
    if isinstance(obj, list):
        return [fill(v, values) for v in obj]
    if isinstance(obj, str):
        if obj.startswith("{") and obj.endswith("}") and obj[1:-1] in values:
            return values[obj[1:-1]]
        return obj.format(**values)
    return obj


def encode_frames(frames, mp4):
    """每一格的 PNG（frames/%05d.png、fps.txt）→ MP4（主機的 ffmpeg）；成功就刪掉 frames"""
    if not (os.path.isdir(frames) and os.listdir(frames)):
        print(f"  沒有畫出動畫（看 {os.path.dirname(mp4)}/animate.log）")
        return False
    fps = int(open(os.path.join(frames, "fps.txt")).read().strip())
    if not shutil.which("ffmpeg"):
        print(f"  主機沒有 ffmpeg（sudo apt install ffmpeg），每一格留在 {frames}；裝好後：\n"
              f"    ffmpeg -framerate {fps} -i {frames}/%05d.png -c:v libx264 -pix_fmt yuv420p {mp4}")
        return False
    r = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i",
                        os.path.join(frames, "%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                        "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", mp4], capture_output=True, text=True)
    if r.returncode == 0:
        shutil.rmtree(frames)
        print(f"  動畫：{mp4}")
        return True
    print(f"  ffmpeg 失敗：{r.stderr.strip()[-300:]}")
    return False


# =============================================================================
# 和 ros_bridge 的連線：commands.jsonl（寫）、events.jsonl（讀）
# =============================================================================
class Run:
    def __init__(self, env, out_dir, with_px4):
        self.env = env
        self.out = out_dir
        self.cout = env.to_container(out_dir)
        self.next_id = 1
        self.events = []
        self.pos = 0
        self.assigned = {}       # uav -> (task_id, version, t)
        self.history = []        # (t, uav, task_id, version)：每次 assigned 改變
        self.positions = {}      # uav -> (x, y, z, t)
        self.armed = {}
        self.known = {}          # uav -> {task_id: 第一次知道的時刻}（task_announced，2026-10-27）
        self.paths = {}          # uav -> [task_id…]（cbba_path：這台目前的 bundle，2026-10-27）
        self.closed = {}         # uav -> {task_id: 收到 task_closed 的時刻}（這台確認任務結束，2026-10-27）
        self.tx = {}             # uav -> [(t, 送出位元組累計, 其中重傳, 其中轉送)]（cbba_tx，2026-11-09）
        self.teammates = {}      # uav -> 最新的 teammates（CB-4 的同組角色與 gate，2026-11-16，itest group）
        self.arrived = {}        # (uav, task_id) -> 假身體到達的時刻（itest group，2026-11-16）
        self.cmd_file = os.path.join(out_dir, "commands.jsonl")
        open(self.cmd_file, "w").close()
        open(os.path.join(out_dir, "events.jsonl"), "w").close()
        cfg_path = env.cfg_path
        if env.dogs:
            # 有狗時（comm、loss 的 --dogs）：ros_bridge 也要訂狗的話題 → 寫一份加了狗的設定（vehicles.ids、ns_map）
            cfg = json.loads(json.dumps(env.cfg))
            cfg["vehicles"]["ids"] = list(env.ids)
            cfg["vehicles"]["ns_map"] = {str(v): env.ns(v) for v in env.ids}
            cfg_path = os.path.join(out_dir, "config_effective.json")
            with open(cfg_path, "w", encoding="utf-8") as f:
                json.dump(cfg, f, ensure_ascii=False, indent=1)
        env.exec(env.sim(), f"exec python3 {env.repo}/docker/itest/ros_bridge.py --config {env.to_container(cfg_path)}"
                 f" --dir {self.cout}" + (" --px4" if with_px4 else ""), detach=True, log=f"{self.cout}/ros_bridge.log",
                 env=env.spawn_env())     # PX4 的位置換成 map 要出生原點
        if not self.wait(lambda e: e["kind"] == "ready", 20):
            raise SystemExit(f"ros_bridge 沒有啟動，看 {out_dir}/ros_bridge.log")

    # ---------- 事件 ----------
    def read(self):
        with open(os.path.join(self.out, "events.jsonl"), "rb") as f:
            f.seek(self.pos)
            chunk = f.read()
        complete = chunk.rfind(b"\n") + 1     # 只處理完整的行（ros_bridge 可能寫到一半）
        self.pos += complete
        new = [json.loads(l) for l in chunk[:complete].decode("utf-8").splitlines() if l.strip()]
        f_id, f_ver = self.env.cfg["fields"]["task_id"], self.env.cfg["fields"]["version"]
        for e in new:
            if e["kind"] == "assigned":
                tid = e["msg"].get(f_id)
                ver = e["msg"].get(f_ver) if f_ver else None
                self.assigned[e["uav"]] = (tid, ver, e["t"])
                self.history.append((e["t"], e["uav"], tid, ver))
            elif e["kind"] == "announced":
                self.known.setdefault(e["uav"], {}).setdefault(e["msg"].get(f_id), e["t"])
            elif e["kind"] == "path":
                self.paths[e["uav"]] = list(e["msg"].get("data") or [])
            elif e["kind"] == "tx":
                self.tx.setdefault(e["uav"], []).append((e["t"], *e["d"]))
            elif e["kind"] == "closed":
                self.closed.setdefault(e["uav"], {}).setdefault(e["msg"].get(f_id), e["t"])
            elif e["kind"] == "teammates":
                self.teammates[e["uav"]] = (e["msg"], e["t"])
            elif e["kind"] == "arrived":
                self.arrived[(e["uav"], e["task_id"])] = e["t"]
            elif e["kind"] == "pos":
                self.positions[e["uav"]] = (e["x"], e["y"], e["z"], e["t"])
            elif e["kind"] == "status":
                self.armed[e["uav"]] = e["armed"]
            elif e["kind"] == "error":
                print(f"  [ros_bridge] 錯誤：{e['error']}")
        self.events.extend(new)
        return new

    def wait(self, pred, timeout, step=0.05):
        """等到某個新事件符合 pred，回傳那個事件；逾時回傳 None"""
        deadline = time.time() + timeout
        while True:
            for e in self.read():
                if pred(e):
                    return e
            if time.time() >= deadline:
                return None
            time.sleep(step)

    def until(self, cond, timeout, step=0.05):
        """等到 cond()（看目前的狀態）成立；回傳成立的時刻，逾時回傳 None"""
        deadline = time.time() + timeout
        while True:
            self.read()
            if cond():
                return time.time()
            if time.time() >= deadline:
                return None
            time.sleep(step)

    def sleep(self, seconds):
        self.until(lambda: False, seconds)

    # ---------- 指令 ----------
    def send(self, op, wait_ack=True, **kw):
        cid = self.next_id
        self.next_id += 1
        with open(self.cmd_file, "a", encoding="utf-8") as f:
            f.write(json.dumps(dict(kw, op=op, id=cid), ensure_ascii=False) + "\n")
        if wait_ack:
            ev = self.wait(lambda e: e.get("id") == cid and e["kind"] in ("ack", "error"), 10)
            if ev is None or ev["kind"] == "error":
                raise RuntimeError(f"ros_bridge 沒有完成 {op}：{ev}")
            return ev
        return None

    def tx_at(self, vid, t):
        """這台在 t 時（之前最後一筆）的送出位元組累計 (全部, 重傳, 轉送)；沒有資料 → None"""
        best = None
        for row in self.tx.get(vid, []):
            if row[0] > t:
                break
            best = row
        return best[1:] if best else None

    def topic(self, kind, vid):
        spec = self.env.cfg["topics"][kind]
        return dict(topic=spec["name"].format(ns=self.env.ns(vid), id=vid), type=spec["type"],
                    reliable=spec.get("reliable", True), transient_local=spec.get("transient_local", False))

    def publish(self, kind, vid, fields):
        return self.send("pub", fields=fields, **self.topic(kind, vid))

    def quit(self):
        try:
            self.send("quit")
        except RuntimeError:
            pass

    # ---------- 查詢 ----------
    def holders(self, tid):
        return sorted(u for u, (t, _, _) in self.assigned.items() if t == tid)

    def ever_held(self, tid, since=0.0):
        return sorted({u for (t, u, task, _) in self.history if task == tid and t >= since})

    def in_paths(self, tid):
        """路徑（bundle）裡有 tid 的載具"""
        return sorted(u for u, p in self.paths.items() if tid in p)


# =============================================================================
# 測試項目
# =============================================================================
class Results:
    def __init__(self):
        self.rows = []

    def add(self, code, name, status, detail, **metrics):
        self.rows.append(dict(code=code, name=name, status=status, detail=detail, metrics=metrics))
        mark = {"PASS": "✓", "FAIL": "✗", "INFO": "·", "SKIP": "-"}[status]
        print(f"  {mark} {code} {name}：{status}　{detail}")

    def write(self, out_dir, title):
        lines = [f"# {title}", "", f"{time.strftime('%Y-%m-%d %H:%M:%S')}", "",
                 "| 項目 | 名稱 | 結果 | 說明 |", "|---|---|---|---|"]
        for r in self.rows:
            lines.append(f"| {r['code']} | {r['name']} | {r['status']} | {r['detail']} |")
        with open(os.path.join(out_dir, "report.md"), "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        with open(os.path.join(out_dir, "report.json"), "w", encoding="utf-8") as f:
            json.dump(self.rows, f, ensure_ascii=False, indent=2)
        n_fail = sum(r["status"] == "FAIL" for r in self.rows)
        n_pass = sum(r["status"] == "PASS" for r in self.rows)
        print(f"\n  通過 {n_pass}、失敗 {n_fail}；報告：{out_dir}/report.md")
        return n_fail


class Suite:
    def __init__(self, env, run, only):
        self.env = env
        self.run = run
        self.cfg = env.cfg
        self.only = only
        self.res = Results()
        self.seq = 0x2000 + int(time.time()) % 0x5000   # 流水號：和之前的執行、BT 的火警（0x8000～）錯開
        self.creator = env.ids[0]

    def want(self, code):
        return not self.only or code in self.only

    def new_task(self, x, y, duration=5.0, creator=None, value=None, task_type=None):
        creator = creator or self.creator
        self.seq += 1
        tid = creator * 65536 + self.seq
        fields = fill(self.cfg["messages"]["new_task"],
                      dict(task_id=tid, x=float(x), y=float(y), duration=float(duration)))
        if value is not None:
            fields["value"] = float(value)
        if task_type is not None:            # 1 空中偵察、2 地面處置（火警）、3 巡邏（2026-11-09，loss 的空地混合任務）
            fields["type"] = int(task_type)
        self.run.publish("new_task", creator, fields)
        return tid, time.time()

    def report(self, vid, tid, success):
        _, ver, _ = self.run.assigned.get(vid, (None, None, None))
        key = "result_success" if success else "result_failure"
        fields = fill(self.cfg["messages"][key], dict(task_id=tid, version=ver if ver is not None else 0))
        if not self.cfg["fields"]["version"]:
            fields.pop("assignment_version", None)
        return self.run.publish("result", vid, fields)   # ros_bridge 的 ack：t = 實際發出的時刻

    def wait_holder(self, tid, timeout, exclude=()):
        """等到有人（不在 exclude 裡）拿到 tid；回傳 (機號, 時刻) 或 (None, None)"""
        t = self.run.until(lambda: [u for u in self.run.holders(tid) if u not in exclude], timeout)
        if t is None:
            return None, None
        return [u for u in self.run.holders(tid) if u not in exclude][0], t

    def wait_released(self, vid, tid, timeout):
        return self.run.until(lambda: self.run.assigned.get(vid, (None,))[0] != tid, timeout)

    def finish(self, tid, timeout=10.0):
        """收尾：讓目前持有者回報完成（失敗的項目也不要留下沒做完的任務干擾後面）"""
        h, _ = self.wait_holder(tid, timeout)
        if h is not None:
            self.report(h, tid, True)
            self.wait_released(h, tid, 5.0)


class GcsPipeline:
    """uav、demo 的新流程（2026-11-26，無人機 BT 改走 uav_adapter 之後）：cbba_gcs 跑閘道（機號 200）＋event_manager，
    任務一律由閘道注入（帶 TaskSpec 的 steps）；偵測（無人機的 adapter、狗、固定監視器）→ 閘道 → event_manager →
    範本（fire_response 等）→ 注入角色。/gcs 的話題用 ros2 topic echo 寫進輸出目錄（gcs 的 DDS 不經 mesh）"""
    AIR = ["mobility_air", "rgb_camera"]
    GROUND = ["mobility_ground", "rgb_camera"]

    def __init__(self, env, run):
        self.env, self.run = env, run
        self.g = env.cfg["group"]
        self.p = env.cfg["pipeline"]
        self.gcs = self.g["container"]
        self.detection_file = os.path.join(run.out, "gcs_detections.txt")
        self.incidents_file = os.path.join(run.out, "gcs_incidents.txt")
        self.orphan_file = os.path.join(run.out, "gcs_orphaned.txt")
        self.seq = int(time.time()) % 100000

    def start(self):
        state, ev_state = f"{self.run.cout}/gw_state", f"{self.run.cout}/ev_state"
        self.env.exec(self.gcs, f"mkdir -p {state}; exec " + self.env.site(self.env.reg(self.g["gateway_start"].format(state_dir=state))) +
                      self.env.cbba_extra(), detach=True,
                      log=f"{self.run.cout}/node_gcs.log")
        for topic, typ, path in (("/gcs/detections", "swarm_interfaces/msg/Detection", self.detection_file),
                                 ("/gcs/incidents", "swarm_interfaces/msg/EventIncident", self.incidents_file),
                                 ("/gcs/task_orphaned", "swarm_interfaces/msg/TaskOrphaned", self.orphan_file),
                                 ("/gcs/capability_faults", "std_msgs/msg/String",           # 2026-12-12：E_HW 的故障能力
                                  os.path.join(self.run.out, "gcs_capability_faults.txt"))):
            self.env.exec(self.gcs, f"exec ros2 topic echo {topic} {typ}", detach=True, log=self.env.to_container(path))
        self.env.exec(self.gcs, f"mkdir -p {ev_state}; exec " + self.env.site(self.env.reg(self.p["events_start"].format(state_dir=ev_state))),
                      detach=True, log=f"{self.run.cout}/node_events.log")
        ok = self.run.until(lambda: self.env.exec(self.gcs, "ros2 service list 2>/dev/null | grep -q '^/gcs/inject_task$'")
                            .returncode == 0, 30, step=1.0)
        return ok is not None and self.env.running(self.gcs, self.g["events_stop_pattern"])

    def stop(self):
        for pat in (self.g["gateway_stop_pattern"], self.g["events_stop_pattern"], self.g["echo_pattern"],
                    self.p.get("camera_stop_pattern", "fixed_camera")):
            self.env.pkill(self.gcs, pat)

    def inject(self, name, x, y, steps, platform=1, caps=None, priority=1, value=100.0, service_time=15.0, revision=1):
        """單獨的任務（不是角色組）：steps 是 TaskSpec 的步驟（list）；回傳 task_id（失敗 None）"""
        self.seq += 1
        spec = json.dumps({"steps": steps}, separators=(",", ":"))
        req = (f"{{incident_id: 'itest_{self.seq}_{name}', revision: {revision}, platform: {platform}, "
               f"required_capabilities: {json.dumps(caps or self.AIR)}, priority: {priority}, "
               f"position: {{x: {float(x)}, y: {float(y)}, z: 0.0}}, value: {float(value)}, "
               f"service_time_s: {float(service_time)}, spec: '{spec}'}}")
        r = self.env.exec(self.gcs, "ros2 service call /gcs/inject_task swarm_interfaces/srv/InjectTask " + shlex.quote(req))
        m = re.search(r"task_id=(\d+)", r.stdout)
        if not m or "accepted=True" not in r.stdout or int(m.group(1)) == 0:
            print(f"  inject_task 失敗（{name}）：{r.stdout.strip()[-300:]} {r.stderr.strip()[-200:]}")
            return None
        return int(m.group(1))

    def air_task(self, name, x, y, duration=5.0, **kw):
        """無人機的巡檢點：go_to → inspect duration 秒（舊型 AIR_RECON 的新寫法）"""
        return self.inject(name, x, y, [{"action": "go_to", "location": {"x": float(x), "y": float(y)}},
                                        {"action": "inspect", "params": {"duration_s": float(duration)}}], **kw)

    def cancel(self, tid):
        self.env.exec(self.gcs, "timeout 10 ros2 topic pub --once -w 1 /gcs/cancel_task swarm_interfaces/msg/Task "
                      + shlex.quote(f"{{task_id: {tid}}}"))

    def detections(self):
        """閘道收到的偵測：[{agent_id, label, detector, source, x, y, received}]"""
        out = []
        for d in self._docs(self.detection_file):
            if isinstance(d, dict) and d.get("label"):
                pos, rec = d.get("position") or {}, d.get("received") or {}
                out.append({"agent_id": int(d.get("agent_id") or 0), "label": str(d["label"]), "detector": str(d.get("detector", "")),
                            "source": str(d.get("source", "")), "x": pos.get("x"), "y": pos.get("y"),
                            "received": (rec.get("sec", 0) + rec.get("nanosec", 0) * 1e-9) if rec else None})
        return out

    def events_now(self):
        """/gcs/incidents 每個事件最新的一則：{event_id: dict}"""
        out = {}
        for d in self._docs(self.incidents_file):
            if isinstance(d, dict) and d.get("event_id"):
                out[str(d["event_id"])] = d
        return out

    def wait_event(self, pred, timeout):
        found = []

        def seen():
            found[:] = [d for d in self.events_now().values() if pred(d)]
            return bool(found)
        self.run.until(seen, timeout, step=0.5)
        return found[0] if found else None

    @staticmethod
    def near(d, x, y, r=3.0):
        p = d.get("position") or {}
        return math.hypot(float(p.get("x", 1e9)) - x, float(p.get("y", 1e9)) - y) <= r

    @staticmethod
    def nearest_event(events, x, y, r=3.0):
        """r 內離 (x, y) 最近的事件；沒有 → None（2026-12-09：任務點太近的 I1～I3 相距 1.5 m，「r 內有任一個」會對到別人的事件，
        三個需求都在第一個結案時就當成做完、標記一起消失）"""
        def d(e):
            p = e.get("position") or {}
            return math.hypot(float(p.get("x", 1e9)) - x, float(p.get("y", 1e9)) - y)
        cands = [e for e in events if d(e) <= r]
        return min(cands, key=d) if cands else None

    @staticmethod
    def _docs(path):
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                parts = f.read().split("\n---")
        except OSError:
            return []
        out = []
        for part in parts:
            try:
                out.append(yaml.safe_load(part))
            except yaml.YAMLError:
                continue   # 寫到一半的最後一則
        return out


# -----------------------------------------------------------------------------
# 通訊（comm）
# -----------------------------------------------------------------------------
class CommSuite(Suite):
    def positions(self):
        pos = {int(k): v for k, v in self.cfg["comm"]["positions"].items()}
        pos.update({vid: u["pos"] for vid, u in self.env.dogs.items()})      # --dogs（2026-11-09）
        return pos

    def nearest(self, x, y, ground=False):
        """離 (x, y) 最近、能做這種任務的那台：空中任務只看無人機、地面任務只看狗（types.hpp 的相容表）"""
        ok = [v for v in self.env.ids if self.env.is_dog(v) == ground]
        pos = self.positions()
        return min(ok, key=lambda v: math.hypot(pos[v][0] - x, pos[v][1] - y))

    def state_on(self, vid):
        x, y = self.positions()[vid]
        fields = fill(self.cfg["messages"]["robot_state"], dict(id=vid, x=float(x), y=float(y)))
        self.run.send("periodic", key=f"rs{vid}", rate=10, fields=fields, **self.run.topic("robot_state", vid))

    def state_off(self, vid):
        self.run.send("stop_periodic", key=f"rs{vid}")

    def start_node(self, vid):
        c = self.cfg["comm"]
        # 狗（--dogs，2026-11-09）：cbba_v60.yaml（agent_type UGV，和 demo 的狗一樣），在自己的容器 cbba_dogK
        cmd = c["dog_start" if self.env.is_dog(vid) else "start"].format(id=vid, ns=self.env.ns(vid))
        # --node-param resend_gap=0.5（2026-11-04，第 5 週比較補發、完成確認的參數）：每台的 cbba_node 都加
        cmd += "".join(f" -p {k}:={v}" for k, v in getattr(self.env, "node_params", []))
        if getattr(self.env, "gdb", False):
            # --gdb（2026-10-27，追 cbba_node 的 Segmentation fault）：在 gdb 底下跑，當掉時把 backtrace 印到 node_uavN.log
            # （要 RelWithDebInfo 編譯才有行號；映像要有 gdb，robot.Dockerfile）
            cmd = cmd.replace("ros2 run ", f'ros2 run --prefix "{GDB_PREFIX}" ', 1)
        tag = getattr(self, "log_tag", "")     # loss 每個掉包率重新啟動時分開記（node_uavN_L30.log），當機的 log 不被蓋掉
        self.env.exec(self.env.uav(vid), "exec " + cmd, detach=True,
                      log=f"{self.run.cout}/node_{self.env.name(vid)}{tag}.log")

    def stop_node(self, vid):
        self.env.pkill(self.env.uav(vid), self.env.node_pattern(vid))

    def tc(self, loss, delay=50, jitter=30):
        for vid in self.env.ids:
            if loss is None:
                self.env.exec(self.env.uav(vid), "mesh_tc.sh clear")
            else:
                self.env.exec(self.env.uav(vid), f"mesh_tc.sh set {loss} {delay} {jitter}", check=True)

    def start_all(self):
        """每台送假的 robot_state、啟動 CBBA Node，等到各台的 assigned 都收到；回傳是否成功"""
        ids = self.env.ids
        for vid in ids:
            self.state_on(vid)
        for vid in ids:
            self.start_node(vid)
        return self.run.until(lambda: all(v in self.run.assigned for v in ids), self.cfg["comm"]["warmup"] + 15)

    def run_all(self):
        env, run, res = self.env, self.run, self.res
        ids = env.ids
        for vid in ids:
            self.state_on(vid)
        for vid in ids:
            self.start_node(vid)
        # C0：節點上線（assigned_task 是 transient_local，開起來就會有一則「沒有任務」）
        t = run.until(lambda: all(v in run.assigned for v in ids), self.cfg["comm"]["warmup"] + 15)
        missing = [v for v in ids if v not in run.assigned]
        res.add("C0", "節點上線、話題看得到", "PASS" if t else "FAIL",
                "各台的 assigned 都收到" if t else
                f"收不到 {[env.name(v) for v in missing]} 的 assigned（節點沒起來或話題名稱不對）")
        if not t:
            return
        run.sleep(self.cfg["comm"]["warmup"])
        b0, t0 = env.mesh_bytes(ids[0]), time.time()
        run.sleep(3.0)
        b1 = env.mesh_bytes(ids[0])
        if b0 is not None and b1 is not None:
            res.add("M", "mesh 流量（待命、沒有任務）", "INFO", f"uav{ids[0]} 約 {(b1 - b0) / (time.time() - t0) / 1024:.1f} kB/s")
        # C1～C8 是無人機之間的空中任務（狗不出價）：有 --dogs 時狗只當旁觀的鄰居（照樣收送封包、經過 tc），
        # 挑「某一台」時只挑無人機；C9 的 blackout 另外用全部的 agent（2026-11-09）
        ids = env.uav_ids

        if self.want("C1"):
            x, y = 18.0, 2.0
            tid, t0 = self.new_task(x, y)
            h, th = self.wait_holder(tid, 5.0)
            if h is None:
                res.add("C1", "任務傳到全隊、只有一台得標", "FAIL", "5 s 內沒有任何一台拿到")
            else:
                run.sleep(2.0)
                ever = run.ever_held(tid, t0)
                ok = run.holders(tid) == [h] and ever == [h]
                near = self.nearest(x, y)
                res.add("C1", "任務傳到全隊、只有一台得標", "PASS" if ok else "FAIL",
                        f"uav{h} 得標，建立 → 指派 {(th - t0) * 1000:.0f} ms" + ("" if ok else f"；拿過的：{ever}") +
                        ("" if h == near else f"（最近的是 uav{near}）"), latency=th - t0)
                if self.want("C2"):
                    t1 = time.time()
                    self.report(h, tid, True)
                    tr = self.wait_released(h, tid, 3.0)
                    run.sleep(2.0)
                    again = [u for u in run.ever_held(tid, t1) if u != h]
                    ok = tr is not None and not again and not run.holders(tid)
                    res.add("C2", "回報完成後全隊不再派這個任務", "PASS" if ok else "FAIL",
                            (f"{(tr - t1) * 1000:.0f} ms 後撤下" if tr else "3 s 內沒有撤下") +
                            (f"；之後又派給 {again}" if again else ""))
                else:
                    self.finish(tid)

        if self.want("C3"):
            tid, _ = self.new_task(18.0, 2.0)
            h, _ = self.wait_holder(tid, 5.0)
            if h is None:
                res.add("C3", "失敗交回、別台接手", "FAIL", "沒有人拿到任務")
            else:
                t1 = time.time()
                self.report(h, tid, False)
                h2, t2 = self.wait_holder(tid, 5.0, exclude=(h,))
                res.add("C3", "失敗交回、別台接手", "PASS" if h2 else "FAIL",
                        f"uav{h} 失敗 → uav{h2}，{(t2 - t1) * 1000:.0f} ms" if h2 else f"uav{h} 失敗後 5 s 沒人接")
                self.finish(tid)

        if self.want("C4"):
            x, y = self.positions()[ids[1]]
            tid, _ = self.new_task(x, y + 5.0)
            h, _ = self.wait_holder(tid, 5.0)
            if h is None:
                res.add("C4", "停止送狀態（等同 PX4 斷線）→ 別台接手", "FAIL", "沒有人拿到任務")
            else:
                t1 = time.time()
                self.state_off(h)
                h2, t2 = self.wait_holder(tid, 10.0, exclude=(h,))
                res.add("C4", "停止送狀態（等同 PX4 斷線）→ 別台接手", "PASS" if h2 else "FAIL",
                        f"uav{h} 停送 → uav{h2}，{t2 - t1:.1f} s" if h2 else f"uav{h} 停送後 10 s 沒人接")
                self.state_on(h)
                self.finish(tid)

        if self.want("C5"):
            x, y = self.positions()[ids[-1]]
            tid, _ = self.new_task(x + 5.0, y - 3.0)
            h, _ = self.wait_holder(tid, 5.0)
            if h is None:
                res.add("C5", "節點整個停止 → 別台接手", "FAIL", "沒有人拿到任務")
            else:
                t1 = time.time()
                self.stop_node(h)
                run.assigned.pop(h, None)      # 停掉的節點不會再更新，從目前狀態拿掉
                h2, t2 = self.wait_holder(tid, 40.0, exclude=(h,))
                res.add("C5", "節點整個停止 → 別台接手", "PASS" if h2 else "FAIL",
                        f"uav{h} 停止 → uav{h2}，{t2 - t1:.1f} s" if h2 else
                        f"uav{h} 停止後 40 s 沒人接（失聯接手：火警 10 s、巡檢 30 s，見 CLAUDE.md；還沒實作時會失敗）")
                self.start_node(h)
                run.until(lambda: h in run.assigned, 15)
                self.finish(tid)

        if self.want("C6"):
            v = ids[1]
            self.stop_node(v)
            run.assigned.pop(v, None)
            run.sleep(2.0)
            self.start_node(v)
            up = run.until(lambda: v in run.assigned, 15)
            run.sleep(3.0)
            x, y = self.positions()[v]
            tid, _ = self.new_task(x + 2.0, y + 2.0)
            h, _ = self.wait_holder(tid, 5.0)
            run.sleep(1.5)
            ok = up and h == v and run.holders(tid) == [v]
            res.add("C6", "重開機後重新加入", "PASS" if ok else "FAIL",
                    f"uav{v} 重開後拿到身邊的任務" if ok else f"重開後：上線 {bool(up)}、持有者 {run.holders(tid)}")
            self.finish(tid)

        if self.want("C7"):
            self.tc(30)
            try:
                tid, t0 = self.new_task(18.0, 2.0)
                h, th = self.wait_holder(tid, 10.0)
                run.sleep(2.0)
                ever = run.ever_held(tid, t0)
                if h is None:
                    res.add("C7", "掉包 30%（延遲 50±30 ms）", "FAIL", "10 s 內沒人拿到")
                else:
                    t1 = time.time()
                    self.report(h, tid, True)
                    tr = self.wait_released(h, tid, 10.0)
                    ok = ever == [h] and tr is not None
                    res.add("C7", "掉包 30%（延遲 50±30 ms）", "PASS" if ok else "FAIL",
                            f"建立 → 指派 {th - t0:.2f} s、完成 → 撤下 " + (f"{tr - t1:.2f} s" if tr else "逾時") +
                            ("" if ever == [h] else f"；重複認領：{ever}"), latency=th - t0)
                    self.finish(tid)
            finally:
                self.tc(None)

        if self.want("C8"):
            far = ids[-1]
            x, y = self.positions()[far]
            self.tc(100)
            try:
                tid, t0 = self.new_task(x + 1.0, y + 1.0)
                h, _ = self.wait_holder(tid, 5.0)
                run.sleep(1.0)
                cut_ok = h == self.creator and run.ever_held(tid, t0) == [self.creator]
            finally:
                self.tc(None)
            run.sleep(8.0)
            ever = run.holders(tid)
            ok = cut_ok and len(ever) <= 1
            res.add("C8", "斷網：只有建立者知道（協調確實走 mesh）；恢復後不重複", "PASS" if ok else "FAIL",
                    (f"斷網時只有 uav{self.creator} 拿到（身邊的 uav{far} 不知道）" if cut_ok else
                     f"斷網時持有者 {run.ever_held(tid, t0)}（應該只有建立者）") + f"；恢復後持有者 {ever}")
            self.finish(tid)

        if self.want("C9"):
            self.blackout()
        if self.want("C10"):
            self.partition()

    def partition(self, cut_sec=8.0):
        """C10：網路分區（2026-12-11）。全隊照機號分成兩群（前半、後半；有狗時空地混在一起），兩群互相收不到、群內照常
        （mesh_partition.sh：收的那端用 tc ingress 丟掉另一群的來源 IP）。和 C9 的全部斷網不同：每一群都還有鄰居，CBBA 會在
        群內照常協調。cut_sec 秒（> lost_timeout 1.5 s、< takeover_patrol 30 s）：
          ① 分區前每台身邊一個任務、各自拿著 → 分區後照樣拿著（另一群失聯，任務鎖著不釋放）
          ② 分區中各自回報 ① 完成 → 群內確認結束
          ③ 分區中每一群各建一個任務，放在「另一群」某台的身邊（全隊看最適合的是對面那台）→ 只有建立的那群知道、
             由群內某一台接來做（群內只有一個持有者），另一群不知道
        恢復後 20 s 內：全隊都知道 ① 完成、③ 的任務；③ 仍由分區中接的那台做（執行中鎖定，對面那台出價再高也不搶），
        沒有重複認領。2026-12-11 第一版沒先完成 ①，③ 排在 ① 後面、一直不是「正在做」，檢查看不到持有者（測試的錯）"""
        run, ids, res, env = self.run, list(self.env.ids), self.res, self.env
        half = len(ids) // 2
        groups = [ids[:half], ids[half:]]
        if self.env.dogs:     # 空地混在一起：兩群各有無人機和狗
            uavs = [v for v in ids if not env.is_dog(v)]
            dogs = [v for v in ids if env.is_dog(v)]
            groups = [uavs[:len(uavs) // 2 + len(uavs) % 2] + dogs[:len(dogs) // 2],
                      uavs[len(uavs) // 2 + len(uavs) % 2:] + dogs[len(dogs) // 2:]]
        side = {v: k for k, g in enumerate(groups) for v in g}
        mesh = {v: env.exec(env.uav(v), "printenv MESH_IP").stdout.strip() for v in ids}
        title = "網路分區：兩群各自協調、恢復後一致、不重複認領"
        pos = self.positions()
        pre = {}
        for i, v in enumerate(ids):
            x, y = pos[v]
            tid, _ = self.new_task(x + 1.5, y + 1.0, creator=ids[(i + 1) % len(ids)],
                                   task_type=2 if env.is_dog(v) else None)
            pre[tid] = v
        if run.until(lambda: all(run.holders(t) == [v] for t, v in pre.items()), 10.0) is None:
            res.add("C10", title, "FAIL", "分區前 10 s 內沒有各自拿到身邊的任務：" +
                    "、".join(f"{t:08X}→{run.holders(t)}" for t in pre))
            for t in pre:
                self.finish(t)
            return
        new, notes = {}, []        # 分區中建的任務 → 建立的那群
        try:
            for v in ids:
                other = [mesh[u] for u in ids if side[u] != side[v]]
                env.exec(env.uav(v), "mesh_partition.sh set " + " ".join(other), check=True)
            t_cut = time.time()
            run.sleep(2.5)                        # > lost_timeout：另一群判定失聯
            kept = all(run.holders(t) == [v] for t, v in pre.items())
            for t, v in pre.items():              # ② 回報完成：③ 的任務才會變成「正在做」
                self.report(v, t, True)
            closed_local = run.until(lambda: all(t in run.closed.get(v, {}) for t, v in pre.items()), 3.0)
            for k, g in enumerate(groups):
                target = groups[1 - k][0]         # 放在另一群第一台的身邊：最適合的是對面那台
                x, y = pos[target]
                # 對面那台若是狗、建立者的群裡也要有能做的（空地混在一起時兩群都有狗、都有無人機）
                tid, _ = self.new_task(x - 1.5, y - 1.0, creator=g[0], task_type=2 if env.is_dog(target) else None)
                new[tid] = k

            def local_ok():
                for t, k in new.items():
                    h = run.holders(t)
                    if len(h) != 1 or side[h[0]] != k:
                        return False
                    if any(t in run.known.get(u, {}) for u in groups[1 - k]):
                        return False
                return True
            local = run.until(local_ok, 5.0)
            holder_in = {t: (run.holders(t) or [None])[0] for t in new}
            leaked = {t: [env.name(u) for u in groups[1 - k] if t in run.known.get(u, {})] for t, k in new.items()}
            run.sleep(max(0.0, cut_sec - (time.time() - t_cut)))
        finally:
            for v in ids:
                env.exec(env.uav(v), "mesh_partition.sh clear")
        t_back = time.time()

        def synced():
            return (all(t in run.closed.get(u, {}) for t in pre for u in ids) and
                    all(t in run.known.get(u, {}) for t in new for u in ids) and
                    all(run.holders(t) == [holder_in[t]] for t in new if holder_in[t] is not None))
        t_sync = run.until(synced, 20.0)
        run.sleep(1.0)
        dup = {t: run.ever_held(t, t_cut) for t in new if len(run.ever_held(t, t_cut)) > 1}
        if not kept:
            notes.append("分區後手上的任務被釋放：" + "、".join(f"{t:08X}→{run.ever_held(t, t_cut)}" for t in pre))
        if closed_local is None:
            notes.append("分區中回報完成後，3 s 內沒有確認結束")
        if local is None:
            notes.append("分區中 5 s 內沒有在建立的那群裡各由一台接、或另一群知道了：" + "、".join(
                f"{t:08X}（群 {k + 1}）→{run.holders(t)}" + (f"，另一群知道：{leaked[t]}" if leaked[t] else "")
                for t, k in new.items()))
        if t_sync is None:
            notes.append("恢復後 20 s 內沒有一致：" + "、".join(
                f"{t:08X} 持有 {run.holders(t)}、不知道的 "
                f"{[env.name(u) for u in ids if t not in run.known.get(u, {})]}" for t in new) +
                ("；沒收到 ① 的完成：" + "、".join(f"{t:08X}@{env.name(u)}" for t in pre for u in ids
                                              if t not in run.closed.get(u, {}))))
        if dup:
            notes.append("重複認領：" + "、".join(f"{t:08X}→{h}" for t, h in dup.items()))
        names = " / ".join("、".join(env.name(v) for v in g) for g in groups)
        ok = not notes
        res.add("C10", title, "PASS" if ok else "FAIL",
                (f"分區 {cut_sec:.0f} s（{names}）：手上的任務照樣拿著、回報完成後群內確認結束；每群各建一個放在對面身邊的任務，由群內 "
                 + "、".join(env.name(holder_in[t]) for t in new) + " 接、對面不知道；恢復後 "
                 f"{t_sync - t_back:.2f} s 全隊一致、持有者不變，沒有重複認領") if ok else "；".join(notes),
                resync=(t_sync - t_back) if t_sync else None)
        for t in new:
            self.finish(t)

    def blackout(self, cut_sec=6.0):
        """C9：100% 斷網（週計畫第 5 週「100% 斷網 → 單機貪婪、安全完成手上的任務」，2026-11-04）。
        每台身邊一個任務（別台建立）、各自拿著 → 全部斷網 cut_sec 秒（> lost_timeout 1.5 s、< takeover_patrol 30 s）：
          ① 失聯後手上的任務照樣拿著（已接受的鎖定，不釋放）
          ② 斷網中各自回報完成 → 本機確認結束（要確認的鄰居都失聯了，不用等）
          ③ 斷網中各台自己建一個新任務 → 只有自己知道、自己接（單機貪婪）
        恢復後：① 的完成全隊都知道（task_closed）、③ 的任務全隊都知道、各在原本那台的路徑裡；
        沒有重複認領（③ 從斷網到結束只有建立者拿過）、完成的沒有再派"""
        run, ids, res = self.run, self.env.ids, self.res
        pos = self.positions()
        pre = {}                                  # 斷網前的任務 → 該拿著的那台
        # 有狗時（--dogs，2026-11-09）：狗身邊的是地面任務（斷網前的是火警、斷網中自己建的是巡邏），空地各自退化成單機
        for i, v in enumerate(ids):
            x, y = pos[v]
            tid, _ = self.new_task(x + 1.5, y + 1.0, creator=ids[(i + 1) % len(ids)],
                                   task_type=2 if self.env.is_dog(v) else None)
            pre[tid] = v
        if run.until(lambda: all(run.holders(t) == [v] for t, v in pre.items()), 10.0) is None:
            res.add("C9", "100% 斷網：各自做完手上的、自己建的自己接；恢復後一致", "FAIL",
                    "斷網前 10 s 內沒有各自拿到身邊的任務：" + "、".join(f"{t:08X}→{run.holders(t)}" for t in pre))
            for t in pre:
                self.finish(t)
            return
        new, notes = {}, []
        self.tc(100)
        try:
            t_cut = time.time()
            run.sleep(2.5)                        # > lost_timeout：互相判定失聯
            kept = all(run.holders(t) == [v] for t, v in pre.items())
            t_done = time.time()
            for t, v in pre.items():
                self.report(v, t, True)
            closed_local = run.until(lambda: all(t in run.closed.get(v, {}) for t, v in pre.items()), 3.0)
            for v in ids:
                x, y = pos[v]
                tid, _ = self.new_task(x - 1.5, y - 1.0, creator=v, task_type=3 if self.env.is_dog(v) else None)
                new[tid] = v
            local = run.until(lambda: all(run.holders(t) == [v] for t, v in new.items()), 3.0)
            run.sleep(max(0.0, cut_sec - (time.time() - t_cut)))
        finally:
            self.tc(None)
        t_back = time.time()

        def synced():
            return (all(t in run.closed.get(u, {}) for t in pre for u in ids) and
                    all(t in run.known.get(u, {}) for t in new for u in ids) and
                    all(run.in_paths(t) == [v] for t, v in new.items()))
        t_sync = run.until(synced, 20.0)
        run.sleep(1.0)
        dup = {t: run.ever_held(t, t_cut) for t, v in new.items() if run.ever_held(t, t_cut) != [v]}
        redone = sorted({task for (tt, _, task, _) in run.history if task in pre and tt > t_done + 0.5})
        if not kept:
            notes.append("失聯後手上的任務被釋放：" + "、".join(f"{t:08X}→{run.ever_held(t, t_cut)}" for t in pre))
        if closed_local is None:
            notes.append("斷網中回報完成後，本機 3 s 內沒有確認結束")
        if local is None:
            notes.append("斷網中自己建的任務 3 s 內沒有自己接")
        if t_sync is None:
            miss_close = [f"{t:08X}@{self.env.name(u)}" for t in pre for u in ids if t not in run.closed.get(u, {})]
            miss_know = [f"{t:08X}@{self.env.name(u)}" for t in new for u in ids if t not in run.known.get(u, {})]
            where = [f"{t:08X}→{run.in_paths(t)}" for t, v in new.items() if run.in_paths(t) != [v]]
            notes.append("恢復後 20 s 內沒有一致：" + "；".join(x for x in (
                ("沒收到完成 " + "、".join(miss_close)) if miss_close else "",
                ("不知道新任務 " + "、".join(miss_know)) if miss_know else "",
                ("路徑不對 " + "、".join(where)) if where else "") if x))
        if dup:
            notes.append("重複認領：" + "、".join(f"{t:08X}→{h}" for t, h in dup.items()))
        if redone:
            notes.append("完成後又派：" + "、".join(f"{t:08X}" for t in redone))
        ok = not notes
        res.add("C9", "100% 斷網：各自做完手上的、自己建的自己接；恢復後一致", "PASS" if ok else "FAIL",
                (f"斷網 {cut_sec:.0f} s：{len(pre)} 台" + (f"（含狗 {len(self.env.dogs)} 隻）" if self.env.dogs else "") +
                 f"手上的任務照樣拿著、回報完成後本機確認結束 "
                 f"{closed_local - t_done:.2f} s、自己建的任務自己接；恢復後 {t_sync - t_back:.2f} s 全隊一致"
                 f"（完成的全隊都知道、新任務都知道而且在原本那台），沒有重複認領、完成後沒有再派")
                if ok else "；".join(notes), resync=(t_sync - t_back) if t_sync else None)
        for t in new:
            self.finish(t)


# -----------------------------------------------------------------------------
# 第 5 週弱網量測（loss）
# -----------------------------------------------------------------------------
class LossSuite(CommSuite):
    """掉包梯度：每個掉包率試驗 trials 次，每次建立 tasks 個任務（預設 9 個、3 台，2026-10-27；原本一台一個），
    多源插單：每個任務放在某一台（理論上的執行者）身邊 2.5 m，由**別台**建立（要靠協商）。理論上每台該分到
    「放在它身邊的那幾個」（9 個 → 每台 3 個；別台的任務遠 20 m，出價一定較低）。只看話題：
      A 送達   每台知道幾個任務（task_announced）：理論上每台都知道全部；記全部送到的時間、截止時送到的比例
      B 分配   每台分到幾個任務（cbba_path 的 bundle）：理論上每台 tasks／台數 個、而且是自己身邊的；
               記每台分到的數量、和最近分配不同的任務數（不在理論執行者的路徑裡、或在兩台以上的路徑裡）。
               「理論執行者」＝離任務最近的那台，**不是 CBBA 保證的結果**：出價看邊際成本，順路的任務幾乎不多花，
               掉包時建立者先搶到、assign_hold 後鎖定，就會分給別台（2026-11-03 分析 20261103_163735_loss）
      覆蓋     每個任務都有一台拿著（收斂）、全部做完（實驗規劃的「任務完成覆蓋率 100%」；週計畫、實驗規劃
               都沒有「每台最少分到幾個」的標準，每台最少～最多只列出來）
      收斂     每個任務恰好在一台的路徑裡（不管對不對）；收斂時間從建立算起。「正確」另外要求是理論上的那台
      重複認領 同一個任務在這次試驗裡被兩台以上當成 current_task 拿過（真的派給兩台的 BT）
      5 s 收斂 收斂時間 ≤ 5 s 而且沒有重複認領（週計畫：30% 掉包 ≥ 95%）
      完成     持有者回報完成 → 全部撤下的時間；回報完成的任務之後沒有再出現在任何一台的 current_task
      頻寬     每個掉包率從第一次試驗到最後一次，各台 mesh 網卡收送的平均 kB/s（tc 只限制送出方向，
               所以實際的單向掉包率就是設定值）
    每次試驗從「三台都沒有任務、再等 idle_gap 秒」開始（掉包時確認完成要 1～3 s）；收尾把這次的任務全部做完
    （含排在路徑後面的）。開始時不乾淨的試驗不計；收不了尾時停止這個掉包率（2026-10-12 第一次量測：
    只收拾看得到持有者的任務，排在後面的留下來變成執行中、沒人回報，之後每一次都被它卡住）

    --via-gateway（2026-12-15，2-1b 的新流程）：任務不再由機器人自己建（new_task），改由閘道（cbba_gcs，機號 200）注入
    角色組，每個角色帶 TaskSpec（go_to → inspect）。每 group_size 個任務（照上面的擺法，相鄰的理論執行者不同台，空地混合）
    組成一件事：同一個 incident、role_index、all_or_nothing、distinct。所以多了 TASK_SPEC（沒收齊不發 current_task）、
    Group Commit（同組都有得標者、穩定 1 s 才各自提交）兩段要在掉包下完成。閘道的 mesh 也一起掉包（tc 套在 cbba_gcs）。
    多量：派出（注入 → 那台真的收到 current_task；含等 TaskSpec、等同組湊齊；只算每台路徑上的第一個，排在後面的要等前一個做完）、
    「5 s 內派出」（全部派出 ≤ 5 s 而且沒有重複認領）。建立者只有閘道（2-1b：機器人的偵測送閘道，不自己建任務）
    """

    def __init__(self, env, run, only, levels, trials, delay, jitter, idle_gap=3.0, tasks=9, window=10.0, fresh=True,
                 via_gateway=False, group_size=3):
        super().__init__(env, run, only)
        self.via_gateway = via_gateway
        self.group_size = min(3, max(1, group_size))     # 角色名稱只有 team_a～c
        self.gcs = env.cfg["group"]["container"]
        self.inject_fail = 0
        self.fresh = fresh            # 每個掉包率重新啟動 cbba_node（2026-10-27）
        self.levels, self.trials, self.delay, self.jitter = levels, trials, delay, jitter
        self.idle_gap = idle_gap
        self.n_tasks = tasks
        self.window = window          # 每次試驗等收斂、送達的上限（s）
        self.tx_window = 10.0         # 頻寬的量測區間：任務注入後固定 10 s（2026-11-09）

    def params_tag(self):
        """--node-param 的設定（寫進 trials.csv、levels.csv，plot_loss.py 依它分成不同的線；空 = 預設值）"""
        return " ".join(f"{k}={v}" for k, v in getattr(self.env, "node_params", []))

    def busy(self):
        """目前拿著任務（current_task）或路徑裡還有任務的載具"""
        none = self.cfg["fields"]["no_task_id"]
        return sorted({u for u, (t, _, _) in self.run.assigned.items() if t not in (None, none)} |
                      {u for u, p in self.run.paths.items() if p})

    def layout(self, k):
        """第 k 次試驗的任務：[(理論執行者, 建立者, x, y, 任務種類)]。第 j 個任務放在 ids[j % n] 身邊 2.5 m（角度每次輪換），
        建立者是別台（輪換），所以每台理論上分到 tasks／n 個（除不盡時前幾台多一個）。
        空地混合（--dogs，2026-11-09，週計畫第 5 週「無人機火警＋地面巡檢點」）：無人機身邊的是空中任務（1）；狗身邊的
        輪流是火警（2，地面處置，建立者是無人機——無人機看到火才發布）和巡檢點（3，建立者照輪換）。
        能做這種任務的其他台都在 20 m 外，理論執行者 = 能力相符的最近那台"""
        ids, pos, uavs = self.env.ids, self.positions(), self.env.uav_ids
        n = len(ids)
        out = []
        for j in range(self.n_tasks):
            oi = j % n
            owner = ids[oi]
            creator = ids[(oi + 1 + (k + j // n) % (n - 1)) % n] if n > 1 else owner
            ttype = 1
            if self.env.is_dog(owner):
                ttype = 2 if (j // n + k) % 2 == 0 else 3
                if ttype == 2:
                    creator = uavs[(j + k) % len(uavs)]
            a = 2 * math.pi * (j // n) / max(1, math.ceil(self.n_tasks / n)) + 0.7 * k
            x, y = pos[owner]
            out.append((owner, creator, x + 2.5 * math.cos(a), y + 2.5 * math.sin(a), ttype))
        return out

    def tc(self, loss, delay=50, jitter=30):
        """--via-gateway：閘道（cbba_gcs）的 mesh 也一起掉包（tc 只影響送出方向，每個容器都要設）"""
        super().tc(loss, delay, jitter)
        if self.via_gateway:
            if loss is None:
                self.env.exec(self.gcs, "mesh_tc.sh clear")
            else:
                self.env.exec(self.gcs, f"mesh_tc.sh set {loss} {delay} {jitter}", check=True)

    def start_gateway(self):
        """閘道：config 的 group.gateway_start（註冊表照用：TaskSpec 檢查），拿掉 site_dir（comm 的位置是抽象的 (0, 0)、(0, 20)…，
        不是 yard 的場域，不檢查區域）。每次啟動世代 + 1（state_dir），task_id 不會和上一次重複"""
        g = self.env.cfg["group"]
        state = f"{self.run.cout}/gw_state"
        cmd = re.sub(r" -p site_dir:=\S+", "", g["gateway_start"].format(state_dir=state))
        tag = getattr(self, "log_tag", "")
        self.env.exec(self.gcs, f"mkdir -p {state}; exec " + self.env.reg(cmd) + self.env.cbba_extra(), detach=True,
                      log=f"{self.run.cout}/node_gcs{tag}.log")
        ok = self.run.until(lambda: self.env.exec(self.gcs, "ros2 service list 2>/dev/null | grep -q '^/gcs/inject_task$'")
                            .returncode == 0, 30, step=1.0)
        return ok is not None

    def stop_gateway(self):
        self.env.pkill(self.gcs, self.env.cfg["group"]["gateway_stop_pattern"])
        self.run.until(lambda: not self.env.running(self.gcs, self.env.cfg["group"]["gateway_stop_pattern"]), 10.0)

    def inject_batch(self, k, level, layout):
        """--via-gateway：把這次試驗的任務照 group_size 分組，一次注入（gcs_inject.py）。
        回傳 {task_id: (理論執行者, 種類)}、這批最後一個被閘道接受的時刻、這批最早到最晚接受差多久"""
        reqs, meta = [], {}
        for j, (o, _creator, x, y, ty) in enumerate(layout):
            gi, ri = divmod(j, self.group_size)
            count = min(self.group_size, len(layout) - gi * self.group_size)
            ground = ty != 1
            steps = [{"action": "go_to", "location": {"x": round(float(x), 2), "y": round(float(y), 2)}},
                     {"action": "inspect", "params": {"duration_s": 5.0}}]
            name = f"g{gi}r{ri}"
            # 角色名稱要是 task_types.yaml 登記過的（閘道有註冊表時拒絕不認得的）：用「一件事派多台」的 team_a～c
            req = {"name": name, "incident_id": f"loss_{level}_{k}_{gi}", "role": f"team_{'abc'[ri]}" if count > 1 else "",
                   "revision": 1, "platform": 2 if ground else 1,
                   "required_capabilities": GcsPipeline.GROUND if ground else GcsPipeline.AIR,
                   # 優先級照舊型任務的對應（火警 P0、空中巡檢 P2、地面巡檢 P3）
                   "priority": {1: 2, 2: 0, 3: 3}[ty], "position": {"x": float(x), "y": float(y)},
                   "value": 100.0, "service_time_s": 5.0, "spec": json.dumps({"steps": steps}, separators=(",", ":"))}
            if count > 1:
                req.update(role_index=ri, role_count=count, all_or_nothing=True, distinct_agent_set=(1 << count) - 1)
            reqs.append(req)
            meta[name] = (o, ty)
        path = os.path.join(self.run.out, f"inject_L{level}_{k + 1}.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(reqs, f, ensure_ascii=False)
        r = self.env.exec(self.gcs, f"python3 {self.env.to_container(os.path.join(HERE, 'gcs_inject.py'))} "
                          f"{self.env.to_container(path)}")
        owner, t_acc = {}, []
        for line in r.stdout.splitlines():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get("accepted") and d.get("task_id"):
                owner[int(d["task_id"])] = meta[d["name"]]
                if d.get("t_resp"):
                    t_acc.append(d["t_resp"])
            elif "name" in d or "error" in d:
                self.inject_fail += 1
                print(f"    注入失敗：{d}")
        if len(owner) < len(layout):
            print(f"    注入只成功 {len(owner)}／{len(layout)} 個：{r.stderr.strip()[-300:]}")
        # t0 ＝ 這批最後一個被接受的時刻：收斂、派出都從全部注入完才算（服務剛連上時偶爾要重送，2026-12-15 冒煙測試晚了 5 s）
        spread = max(t_acc) - min(t_acc) if t_acc else 0.0
        if spread > 0.5:
            print(f"    注入這批前後差 {spread:.2f} s（有請求重送）")
        return owner, (max(t_acc) if t_acc else time.time()), spread

    def restart_all(self):
        """三台 cbba_node 全部關掉再開（全新的 session、不記得之前的任務），等到都上線"""
        run, ids = self.run, self.env.ids
        if self.via_gateway:               # 閘道也重開（新的世代、不記得之前的任務）
            self.stop_gateway()
        for v in ids:
            self.stop_node(v)
        run.until(lambda: not any(self.env.running(self.env.uav(v), self.env.node_pattern(v))
                                  for v in ids), 10.0)
        for v in ids:                         # 舊節點的狀態不算數；新節點的 transient_local 話題會重新送來
            run.assigned.pop(v, None)
            run.paths.pop(v, None)
        for v in ids:
            self.start_node(v)
        if self.via_gateway:
            self.start_gateway()
        run.until(lambda: all(v in run.assigned for v in ids), self.cfg["comm"]["warmup"] + 15)
        run.sleep(self.cfg["comm"]["warmup"])

    def all_closed(self, tasks):
        """這些任務每一台都確認結束了（都發了 task_closed）"""
        return all(t in self.run.closed.get(v, {}) for v in self.env.ids for t in tasks)

    def settle(self, timeout=30.0):
        """試驗隔離（2026-10-27 加強）：等到上一次的任務**全隊都確認結束**（每台的 task_closed），而且三台都沒有任務
        （current_task、路徑都空），再等 idle_gap 秒還是如此才算乾淨；回傳是否乾淨。
        原本只等 current_task 空 10 s：高掉包時完成確認要好幾秒，上一次的任務還開著就開始下一次，70% 時 19 次有 11 次不計"""
        prev = getattr(self, "prev_tasks", [])
        if self.run.until(lambda: self.all_closed(prev) and not self.busy(), timeout) is None:
            return False
        self.run.sleep(self.idle_gap)
        return self.all_closed(prev) and not self.busy()

    def close_all(self, tasks, timeout=30.0):
        """收尾：這次試驗的每個任務（含排在路徑後面、之後才輪到的）都等到有人拿到（current_task）就回報完成，
        直到每個任務都**全隊確認結束**（每台都發了 task_closed；2026-10-27 起，原本只看 current_task 撤下）。
        記錄每個任務：done_at 回報完成、released 執行那台撤下、closed 全隊確認。回傳做不完（時限內沒有全隊確認）的任務數"""
        run, ids = self.run, self.env.ids
        reported = {}                         # 任務 → 回報過的持有者
        self.done_at, self.released, self.closed_at = {}, {}, {}
        deadline = time.time() + timeout
        while True:
            run.read()
            for t in tasks:
                held = run.holders(t)
                for h in held:
                    if reported.get(t) != h:      # 換了持有者（失聯接手等）也要回報
                        ack = self.report(h, t, True)
                        reported[t] = h
                        # 回報時刻 = ros_bridge 實際發出 task_result 的時刻（ack 的 t，和事件同一個時鐘）。
                        # 2026-10-27 用迴圈開頭的時刻：比後面任務的派出還早，「完成後又派」84 次（實際 2 次）；
                        # 10-28 用 report() 回來的時刻：等 ack 期間 0% 時全隊已經確認完，「→全隊確認」變成 −0.02 s
                        self.done_at.setdefault(t, ack["t"] if ack and "t" in ack else time.time())
                if t in reported and not held:
                    self.released.setdefault(t, time.time())
                if t not in self.closed_at and all(t in run.closed.get(v, {}) for v in ids):
                    self.closed_at[t] = max(run.closed[v][t] for v in ids)
            now = time.time()
            if len(self.closed_at) == len(tasks):
                return 0
            if now >= deadline:
                return len(tasks) - len(self.closed_at)
            run.sleep(0.1)

    def trial(self, level, k):
        run, ids = self.run, self.env.ids
        clean = self.settle()                    # 上一次的任務還沒全部結束時，這一次不算進統計
        t0 = time.time()
        owner = {}                               # 任務 → 理論上的執行者
        ttype = {}                               # 任務 → 種類（1 空中、2 火警、3 巡檢）
        spread = 0.0
        if self.via_gateway:
            got_ids, t0, spread = self.inject_batch(k, level, self.layout(k))   # t0：這批全部被閘道接受的時刻
            for tid, (o, ty) in got_ids.items():
                owner[tid] = o
                ttype[tid] = ty
        else:
            for o, creator, x, y, ty in self.layout(k):
                tid, _ = self.new_task(x, y, creator=creator, task_type=ty if self.env.dogs else None)
                owner[tid] = o
                ttype[tid] = ty
        tasks = list(owner)
        expect = {v: sum(o == v for o in owner.values()) for v in ids}

        def n_known(v):
            return sum(t in run.known.get(v, {}) for t in tasks)

        def all_known():
            return all(n_known(v) == len(tasks) for v in ids)

        def partition():                         # 每個任務恰好在一台的路徑裡
            return all(len(run.in_paths(t)) == 1 for t in tasks)

        def correct():
            return all(run.in_paths(t) == [owner[t]] for t in tasks)

        # 等到「全部送到而且分配正確」或 window 秒；途中記下第一次收斂、第一次正確的時刻
        t_conv = t_corr = None
        deadline = t0 + self.window
        while True:
            run.read()
            now = time.time()
            if t_conv is None and partition():
                t_conv = now
            if t_corr is None and correct():
                t_corr = now
            if (t_corr is not None and all_known()) or now >= deadline:
                break
            run.sleep(0.05)
        if t_conv is not None:
            run.sleep(1.0)                               # 收斂之後 1 s 再看最後的分配
            if not partition():                          # 又變了：不算收斂（之後還會再動）
                t_conv = t_corr = None
        # 頻寬（2026-11-09，週計畫第 5 週）：任務注入後固定 tx_window 秒（10 s）的送出位元組，每個掉包率用同樣的區間；
        # 區間結束前不收尾（不然收斂快的掉包率會把完成宣告算進來，不公平）
        run.sleep(max(0.0, t0 + self.tx_window + 0.3 - time.time()))
        run.read()
        tx0 = {v: run.tx_at(v, t0) for v in ids}
        tx1 = {v: run.tx_at(v, t0 + self.tx_window) for v in ids}
        tx_ok = [v for v in ids if tx0[v] is not None and tx1[v] is not None]
        tx_sum = [sum(tx1[v][k] - tx0[v][k] for v in tx_ok) for k in range(3)] if tx_ok else [None] * 3
        # A 送達：每台知道幾個、全部送到的時間（ros_bridge 收到 task_announced 的時刻）
        known = {v: n_known(v) for v in ids}
        last_known = [run.known[v][t] for v in ids for t in tasks if t in run.known.get(v, {})]
        known_s = max(last_known) - t0 if all_known() and last_known else None
        # B 分配：每台路徑裡有幾個這次的任務、幾個和最近分配不同
        got = {v: sum(t in run.paths.get(v, []) for t in tasks) for v in ids}
        wrong = sum(run.in_paths(t) != [owner[t]] for t in tasks)
        dup = sum(len(run.ever_held(t, t0)) > 1 for t in tasks)
        # 跨能力（2026-11-09）：空中任務出現在狗、地面任務出現在無人機的路徑或 current_task（應該永遠是 0）
        cross = sum(any(self.env.is_dog(u) == (ttype[t] == 1) for u in set(run.ever_held(t, t0)) | set(run.in_paths(t)))
                    for t in tasks)
        conv = t_conv - t0 if t_conv is not None else None
        corr = t_corr - t0 if t_corr is not None else None
        # 派出（2026-12-15）：注入 → 第一次真的出現在某台的 current_task（新流程含等 TaskSpec、等同組湊齊）。
        # 只算每台路徑上的第一個（排在後面的要等前一個做完才派，和網路無關；冒煙測試每台 2 個時只派出 6／12）
        heads = {next((t for t in run.paths.get(v, []) if t in owner), None) for v in ids} - {None}
        first = {}
        for (tt, _u, task, _v) in run.history:
            if task in heads and tt >= t0 and task not in first:
                first[task] = tt - t0
        disp = sorted(first.values())
        disp_med = disp[len(disp) // 2] if disp else None
        disp_all = max(disp) if heads and len(disp) == len(heads) else None

        t1 = time.time()
        leftover = self.close_all(tasks, timeout=30.0 + 5.0 * len(tasks))   # 每台依序做完路徑上的幾個
        self.prev_tasks = tasks
        med = lambda xs: sorted(xs)[len(xs) // 2] if xs else None
        rel = [self.released[t] - self.done_at[t] for t in tasks if t in self.released and t in self.done_at]
        clo = [self.closed_at[t] - self.done_at[t] for t in tasks if t in self.closed_at and t in self.done_at]
        rel_s, close_s = med(rel), med(clo)
        batch_s = max(self.closed_at.values()) - t1 if tasks and len(self.closed_at) == len(tasks) else None
        # 完成後又派：回報完成之後，這個任務又出現在某台的 current_task（2026-10-27 修正：原本和量測當下的路徑比，
        # 完成後其他任務重新規劃、換台是正常的，被算成「又派」）
        reassigned = sum(any(task == t and tt > self.done_at[t] for (tt, _, task, _) in run.history)
                         for t in tasks if t in self.done_at)
        fmt_counts = lambda d: "/".join(str(d[v]) for v in ids)
        row = dict(loss=level, trial=k + 1, node_params=self.params_tag(), clean=int(clean), tasks=len(tasks),
                   known_s=round(known_s, 3) if known_s is not None else "",
                   known_pct=round(100.0 * sum(known.values()) / (len(tasks) * len(ids)), 1),
                   known_per_agent=fmt_counts(known),
                   conv_s=round(conv, 3) if conv is not None else "",
                   correct_s=round(corr, 3) if corr is not None else "",
                   expected_per_agent=fmt_counts(expect), got_per_agent=fmt_counts(got), wrong=wrong,
                   converged_5s=int(conv is not None and conv <= 5.0 and dup == 0),
                   correct_5s=int(corr is not None and corr <= 5.0 and dup == 0), duplicates=dup,
                   release_s=round(rel_s, 3) if rel_s is not None else "",
                   close_s=round(close_s, 3) if close_s is not None else "",
                   close_max_s=round(max(clo), 3) if clo else "",
                   batch_s=round(batch_s, 3) if batch_s is not None else "", reassigned_after_done=reassigned,
                   cross_type=cross, ground_tasks=sum(ty != 1 for ty in ttype.values()),
                   agents="/".join(self.env.name(v) for v in ids),
                   via_gateway=int(self.via_gateway), group_size=self.group_size if self.via_gateway else 1,
                   inject_spread_s=round(spread, 3),
                   dispatch_median_s=round(disp_med, 3) if disp_med is not None else "",
                   dispatch_all_s=round(disp_all, 3) if disp_all is not None else "",
                   dispatched_5s=int(disp_all is not None and disp_all <= 5.0 and dup == 0),
                   tx_window_s=self.tx_window, tx_vehicles=len(tx_ok),
                   tx_total_bytes=tx_sum[0] if tx_sum[0] is not None else "",
                   tx_retry_bytes=tx_sum[1] if tx_sum[1] is not None else "",
                   tx_relay_bytes=tx_sum[2] if tx_sum[2] is not None else "",
                   # 每台平均 TX（kB/s）＝ Σ 送出位元組 ／（台數 × 區間）
                   tx_kBps=round(tx_sum[0] / (len(tx_ok) * self.tx_window) / 1024, 3) if tx_ok else "",
                   retry_kBps=round(tx_sum[1] / (len(tx_ok) * self.tx_window) / 1024, 3) if tx_ok else "",     # *_per_agent 的順序（plot_tasks.py 的標籤）
                   leftover=leftover)
        mark = f"{conv:.2f} s" if conv is not None else "未收斂"
        print(f"    {level:>3}% #{k + 1:<3} 送達 " + (f"{known_s:.2f} s" if known_s is not None else
                                                    f"{row['known_pct']:.0f}%（{fmt_counts(known)}）") +
              f"　分配 {fmt_counts(got)}（理論 {fmt_counts(expect)}" + (f"，非最近 {wrong}" if wrong else "") + "）" +
              f"　收斂 {mark}　重複 {dup}" +
              (f"　派出 " + (f"{len(heads)} 個都 {disp_all:.2f} s" if disp_all is not None else f"{len(disp)}／{len(heads)}")
               if self.via_gateway else "") +
              "　完成→撤下 " + (f"{rel_s:.2f} s" if rel_s is not None else "—") +
              "、→全隊確認 " + (f"{close_s:.2f} s" if close_s is not None else "—") +
              (f"　完成後又派 {reassigned}" if reassigned else "") + (f"　跨能力 {cross}" if cross else "") +
              ("" if clean else "　（開始時還有任務，不計）") + (f"　做不完 {leftover}" if leftover else ""))
        return row

    def run_all(self):
        env, run, res = self.env, self.run, self.res
        if not self.start_all():
            res.add("L0", "節點上線", "FAIL", "收不到各台的 assigned")
            return
        if self.via_gateway and not self.start_gateway():
            res.add("L0", "閘道上線", "FAIL", "30 s 內沒有 /gcs/inject_task（node_gcs.log）")
            return
        run.sleep(self.cfg["comm"]["warmup"])
        rows, levels = [], []
        crashed = []
        for li, level in enumerate(self.levels):
            if self.fresh and li > 0:
                # 試驗隔離（2026-10-27）：每個掉包率重新啟動三台 cbba_node，前一個掉包率的任務（已結束的會一直記著）
                # 不帶到下一個；量測只看這個掉包率自己的任務
                self.log_tag = f"_L{level}"
                self.restart_all()
            self.prev_tasks = []
            self.tc(level, self.delay, self.jitter) if level > 0 else self.tc(None)
            try:
                run.sleep(2.0)
                b0 = {v: env.mesh_bytes(v) for v in env.ids}
                tb = time.time()
                lv = []
                for k in range(self.trials):
                    lv.append(self.trial(level, k))
                    dead = [v for v in env.ids if not env.running(env.uav(v), self.env.node_pattern(v))]
                    if dead:                          # 節點當掉（2026-10-27 遇過 Segmentation fault）：看 node_uavN.log
                        crashed += [(level, k + 1, v) for v in dead]
                        print(f"    {level}% 第 {k + 1} 次之後 {[env.name(v) for v in dead]} 的 cbba_node 不在了"
                              f"（看 node_*.log），停止這個掉包率")
                        lv[-1]["leftover"] = max(lv[-1]["leftover"], 1)
                        break
                    if lv[-1]["leftover"]:            # 收不了尾：後面的試驗會被留下的任務干擾，這個掉包率停止
                        print(f"    {level}% 第 {k + 1} 次有 {lv[-1]['leftover']} 個任務做不完，停止這個掉包率")
                        break
                dt = time.time() - tb
                b1 = {v: env.mesh_bytes(v) for v in env.ids}
            finally:
                self.tc(None)
            rows += lv
            aborted = lv[-1]["leftover"] > 0
            n_all = len(lv)
            covered = sum(r["conv_s"] != "" for r in lv)          # 每個任務恰好一台拿著
            finished = sum(r["leftover"] == 0 for r in lv)        # 這次的任務全部做完、全隊確認
            lv = [r for r in lv if r["clean"] and not r["leftover"]]   # 開始時不乾淨、收不了尾的不計
            if not lv:
                res.add(f"L{level}", f"掉包 {level}%", "FAIL", "沒有可以統計的試驗（每次開始時都還有任務、或收不了尾）")
                break
            kbs = [(b1[v] - b0[v]) / dt / 1024 for v in env.ids if b0[v] is not None and b1[v] is not None]
            convs = sorted(r["conv_s"] for r in lv if r["conv_s"] != "")
            corrs = sorted(r["correct_s"] for r in lv if r["correct_s"] != "")
            knows = sorted(r["known_s"] for r in lv if r["known_s"] != "")
            rels = sorted(r["release_s"] for r in lv if r["release_s"] != "")
            clos = sorted(r["close_s"] for r in lv if r["close_s"] != "")
            txs = sorted(r["tx_kBps"] for r in lv if r.get("tx_kBps", "") != "")
            rts = sorted(r["retry_kBps"] for r in lv if r.get("retry_kBps", "") != "")
            q = lambda xs, p: xs[min(len(xs) - 1, int(p * len(xs)))] if xs else None
            # 每台平均分到幾個（理論值每次都一樣，取第一次的）
            got = [[int(c) for c in r["got_per_agent"].split("/")] for r in lv]
            got_mean = "/".join(f"{sum(g[i] for g in got) / len(got):.1f}" for i in range(len(env.ids)))
            got_min = "/".join(str(min(g[i] for g in got)) for i in range(len(env.ids)))
            got_max = "/".join(str(max(g[i] for g in got)) for i in range(len(env.ids)))
            uneven = sum(r["got_per_agent"] != r["expected_per_agent"] for r in lv)
            summary = dict(loss=level, node_params=self.params_tag(), trials=len(lv), tasks=self.n_tasks,
                           known_rate=sum(r["known_s"] != "" for r in lv) / len(lv),
                           known_median=q(knows, 0.5), known_p90=q(knows, 0.9),
                           known_pct_mean=round(sum(r["known_pct"] for r in lv) / len(lv), 1),
                           expected_per_agent=lv[0]["expected_per_agent"], got_per_agent_mean=got_mean,
                           got_per_agent_min=got_min, got_per_agent_max=got_max, uneven=uneven,
                           coverage_rate=covered / n_all if n_all else None,
                           finished_rate=finished / n_all if n_all else None,
                           correct_rate=sum(r["wrong"] == 0 for r in lv) / len(lv),
                           wrong=sum(r["wrong"] for r in lv), correct_5s=sum(r["correct_5s"] for r in lv) / len(lv),
                           correct_median=q(corrs, 0.5),
                           rate_5s=sum(r["converged_5s"] for r in lv) / len(lv),
                           conv_median=q(convs, 0.5), conv_p90=q(convs, 0.9), not_converged=len(lv) - len(convs),
                           duplicates=sum(r["duplicates"] for r in lv), release_median=q(rels, 0.5),
                           close_median=q(clos, 0.5), close_p90=q(clos, 0.9),
                           reassigned=sum(r["reassigned_after_done"] for r in lv),
                           cross_type=sum(r["cross_type"] for r in lv), dogs=len(env.dogs),
                           mesh_kBps=round(sum(kbs) / len(kbs), 2) if kbs else None,
                           via_gateway=int(self.via_gateway), group_size=self.group_size if self.via_gateway else 1,
                           dispatch_rate_5s=sum(r["dispatched_5s"] for r in lv) / len(lv),
                           dispatch_median=q(sorted(r["dispatch_median_s"] for r in lv if r["dispatch_median_s"] != ""), 0.5),
                           dispatch_all_median=q(sorted(r["dispatch_all_s"] for r in lv if r["dispatch_all_s"] != ""), 0.5),
                           dispatch_all_p90=q(sorted(r["dispatch_all_s"] for r in lv if r["dispatch_all_s"] != ""), 0.9),
                           not_dispatched=sum(r["dispatch_all_s"] == "" for r in lv),
                           tx_kBps_median=q(txs, 0.5), tx_kBps_p90=q(txs, 0.9),
                           retry_kBps_median=q(rts, 0.5), retry_kBps_p90=q(rts, 0.9))
            levels.append(summary)
            fmt = lambda v: f"{v:.2f} s" if v is not None else "—"
            ok = (level != 30 or summary["rate_5s"] >= 0.95) and not aborted and summary["cross_type"] == 0
            n_ground = lv[0].get("ground_tasks", 0)
            name = f"掉包 {level}%（延遲 {self.delay}±{self.jitter} ms，{self.n_tasks} 個任務" + \
                (f"，閘道注入、每組 {self.group_size} 個角色（all-or-nothing）" if self.via_gateway else "") + \
                (f"（空中 {self.n_tasks - n_ground}＋地面 {n_ground}），{len(env.uav_ids)} 架無人機＋{len(env.dogs)} 隻狗"
                 if env.dogs else "") + \
                (f"，{self.params_tag()}" if self.params_tag() else "") + "）"
            res.add(f"L{level}A", name + "：送達（每台知道幾個任務）", "INFO",
                    f"全部送到 {summary['known_rate'] * 100:.0f}%（{len(lv)} 次）、平均送到 {summary['known_pct_mean']}%、"
                    f"送到時間中位數 {fmt(summary['known_median'])}、P90 {fmt(summary['known_p90'])}", **summary)
            res.add(f"L{level}B", name + "：分配（每台分到幾個任務）", "INFO",
                    f"理論 {summary['expected_per_agent']}、平均分到 {summary['got_per_agent_mean']}、"
                    f"每台最少 {summary['got_per_agent_min']}、最多 {summary['got_per_agent_max']}"
                    f"（和理論不同 {uneven}／{len(lv)} 次）；任務覆蓋：每個任務都有人拿 "
                    f"{summary['coverage_rate'] * 100:.0f}%、全部做完 {summary['finished_rate'] * 100:.0f}%（{n_all} 次）；"
                    f"和最近分配一致 {summary['correct_rate'] * 100:.0f}%（不一致的任務共 {summary['wrong']} 個；"
                    f"理論＝離任務最近的那台，不是 CBBA 保證的結果）、"
                    f"5 s 內一致 {summary['correct_5s'] * 100:.0f}%、一致時間中位數 {fmt(summary['correct_median'])}")
            res.add(f"L{level}", name + "：收斂（無衝突）",
                    ("PASS" if ok else "FAIL") if level == 30 or aborted or summary["cross_type"] else "INFO",
                    f"5 s 內收斂 {summary['rate_5s'] * 100:.0f}%（{len(lv)} 次；每個任務恰好一台拿著，不管分得對不對，對不對看 B）、"
                    f"收斂中位數 {fmt(summary['conv_median'])}、"
                    f"P90 {fmt(summary['conv_p90'])}、未收斂 {summary['not_converged']}、重複認領 {summary['duplicates']}、"
                    f"完成→本機撤下 {fmt(summary['release_median'])}、完成→全隊確認 {fmt(summary['close_median'])}"
                    f"（P90 {fmt(summary['close_p90'])}）、完成後又派 {summary['reassigned']}、"
                    f"網卡收＋送 {summary['mesh_kBps']} kB/s/台（參考；tc 丟掉的不算）" +
                    (f"、跨能力 {summary['cross_type']}（空中任務給狗、地面任務給無人機，應該是 0）" if env.dogs else "") +
                    (f"；每台 TX（CBBA，UDP 14600，注入後 10 s）中位數 {summary['tx_kBps_median']:.2f} kB/s、"
                     f"P90 {summary['tx_kBps_p90']:.2f}，其中重傳 {summary['retry_kBps_median']:.2f}／"
                     f"{summary['retry_kBps_p90']:.2f} kB/s" if summary["tx_kBps_median"] is not None else "") +
                    ("；**有任務做不完，提早停止**" if aborted else ""))
            if self.via_gateway:
                # 新流程（2026-12-15）：注入 → 真的派到 BT（current_task），含等 TaskSpec、同組湊齊。30% 照週計畫的 ≥ 95%
                ok_d = summary["dispatch_rate_5s"] >= 0.95 and not aborted
                res.add(f"L{level}D", name + "：派出（注入 → 每台路徑上的第一個任務到了它的 current_task）",
                        ("PASS" if ok_d else "FAIL") if level == 30 else "INFO",
                        f"5 s 內全部派出 {summary['dispatch_rate_5s'] * 100:.0f}%（{len(lv)} 次；而且沒有重複認領）、"
                        f"全部派出中位數 {fmt(summary['dispatch_all_median'])}、P90 {fmt(summary['dispatch_all_p90'])}、"
                        f"每個任務派出中位數 {fmt(summary['dispatch_median'])}、沒全部派出 {summary['not_dispatched']} 次")
            if aborted and not self.fresh:        # 沒有重新啟動時，留下的任務會干擾之後的掉包率
                break
        if self.inject_fail:
            res.add("LI", "閘道注入", "FAIL", f"有 {self.inject_fail} 個任務注入失敗（看輸出的「注入失敗」、node_gcs.log）")
        if crashed:
            res.add("LX", "cbba_node 當掉", "FAIL", "、".join(f"{lv}% 第 {k} 次之後 uav{v}" for lv, k, v in crashed) +
                    "（node_uavN.log；--gdb 會印 backtrace）")
        for name, data in (("trials.csv", rows), ("levels.csv", levels)):
            with open(os.path.join(run.out, name), "w", encoding="utf-8") as f:
                f.write(",".join(data[0].keys()) + "\n")
                for r in data:
                    f.write(",".join("" if v is None else str(v) for v in r.values()) + "\n")
        print(f"  畫圖：python3 docker/itest/plot_loss.py {run.out}")


# =============================================================================
# 角色組（group，CB-4，2026-11-16）：閘道注入角色組，跨容器（真的 UDP、mesh）驗證 CB-4 三批
# =============================================================================
class GroupSuite(CommSuite):
    """團隊 CBBA（CB-4 與任務欄位補齊）的整合測試：閘道（cbba_gcs，機號 200）＋無人機＋狗（--dogs N）的 cbba_node，
    載具是 ros_bridge 的假身體（不用真的 BT），BT 的回報由測試代替。
    2026-11-23 起（L5＋L6 C 批）偵測走正式的 event_manager（cbba_gcs，swarm_events）：偵測串流 → 閘道 → 事件（L2 累積、
    L3 關聯、L4 假 VLM fake_vlm.py、L5 狀態機）→ 範本展開（event_rules.yaml）→ inject_task；降級（fallback_request）也由
    event_manager 派子事件。單純測閘道、CBBA 行為的項目（G10～G13、G16、G17、G20、G21）照舊直接注入。

    2026-11-22 起照使用者的三個場景：**每個場景是一次連續的模擬**，主要事件照劇情發生，檢查點在同一次模擬裡依序驗證
    （不是每一項各自做完、歸位，再剪成影片）。場景開始時假身體放回出發點（和 Gazebo yard 一樣），之後不再重設。
      場景一 入侵事件＋火警事件完整閉環（14）：G0 上線；dog1 偵測到人 → 閘道 → 入侵範本（UAV 空中監看 optional、front、rear、
        不限平台的 observer；all-or-nothing、distinct、會合、等 UAV 定位）→ G14D 去重、G4 distinct、G8 異質分工（observer 由
        TDR 出價最高者）→ G3 先到的狗在會合點等同伴 → G1 兩隻都到了還在等定位、UAV 定位後 OPEN → 人移動、UAV 更新事件 G2 →
        Planner 只改版 front、rear G6 → 完成 G14。UAV 看到反光（誤報）→ 要核准 → 值班拒絕；UAV 看到火 → Planner 第一次的 spec
        錯了被擋 G20 → 一隻狗離線 → 改正、要核准 G18 → 核准 → 狗接地面角色、無人機出價 0 G15 → 離線的狗回來補到定義 G15R →
        回報帶步數、附件、最後位置、證據 G19
      場景二 資源不足＋失聯＋降級恢復（6）：無人機停飛 → optional 空中角色略過 G12 → 要 4 隻狗的事件湊不齊、整組取消＋fallback G5
        → Planner 改成單狗確認 G7 → 那隻斷線、10 s 後別隻接手 G9 → 無人機恢復、兩隻狗被人工接管、剩下那隻也斷線 → 接手逾時才
        fallback G10 → 值班取消一個角色、連鎖撤銷 G11
      場景三 禁區＋協同排程＋優先級搶占（5）：禁狗區的觀察點由無人機接、限狗的被拒 G16 → 巡檢中的狗接下要等 UAV 觀測的地面角色
        G17 → 唯一能做的狗被 P0 搶占、做完接回 P3 G13 → 搶走 all-or-nothing 組裡的角色 G22A（別隻接走）、G22B（只有它能做、
        做完接回）→ 同級搶占遲滯 G21A → 狗都被接管時的 P0 看門狗 G21B
      場景四 事件流水線（3，2-1 階段 1）：VLM 中信心只派 1 隻 E3 → 遺留物（P2）和火（P0）同時、只剩 1 隻狗先做火 E5 →
        同一區 5 件火警、上限 3 → 合併成區域巡查 E9
      L5＋L6 C 批另外加在場景一、二：小位移不重新拍賣 E6、事件依有效進度聚合 EP1（改版後退回）、EP2（接手後退回）
    任務點依 --seed 在整個 yard 隨機（spot()）。--only 給場景（S1～S4）或其中的檢查點，會跑整個場景。
    結束後畫 group.mp4（animate_group.py：原速，三個場景各一段，標題列顯示檢查點進度）"""

    def __init__(self, env, run, only, seed=0):
        super().__init__(env, run, only)
        self.g = env.cfg["group"]
        # 任務點依種子在整個 yard 隨機（2026-11-20 使用者：原本都是載具旁邊幾公尺，要丟遠一點才是真的測）；
        # --seed 重現，記在 group_plan.json 與報告
        self.seed = seed
        self.rng = random.Random(seed)
        yard = env.cfg["worlds"]["yard"]["demo"]
        self.area = yard.get("area", [-46.0, 46.0, -36.0, 36.0])
        self.keep_out = yard.get("keep_out", [])
        self.gcs = self.g["container"]
        self.incident_file = os.path.join(run.out, "gcs_incident_updates.txt")
        self.fallback_file = os.path.join(run.out, "gcs_fallback_request.txt")
        self.detection_file = os.path.join(run.out, "gcs_detections.txt")
        self.k = 0
        self.last_inject = {}
        self.plan = {"segments": [], "tasks": {}, "vehicles": {}, "seed": seed}
        self.offline = set()     # 斷線中的載具（crash）：它最後的 current_task 還留在 run.assigned，不能當成持有者
        self.zones = load_zones()   # yard 的區域（安全錨點、注入前檢查、G16）
        self.last_reject = ""
        # G17～G21（2026-11-20）：閘道其他話題的紀錄
        self.approval_file = os.path.join(run.out, "gcs_approvals.txt")
        self.report_file = os.path.join(run.out, "gcs_task_reports.txt")
        self.orphan_file = os.path.join(run.out, "gcs_task_orphaned.txt")
        self.evidence_file = os.path.join(run.out, "gcs_incident_evidence.txt")
        self.pending_approval = {}
        # L5＋L6 C 批（2026-11-23）：event_manager 的輸出、值班通知、假 VLM 的回覆表
        self.incidents_file = os.path.join(run.out, "gcs_incidents.txt")
        self.notices_file = os.path.join(run.out, "gcs_operator_notices.txt")
        self.vlm_file = os.path.join(run.out, "vlm_overrides.json")
        self.set_vlm({})

    # ---------- 隨機任務點（2026-11-20） ----------
    def spot(self, platform, near=None, rmin=12.0, rmax=45.0, away=(), gap=5.0, check=None, obstacles=True):
        """yard 裡隨機一個點：圍牆內（邊緣留 3 m）、不在設備上（keep_out）、這個平台可以進（禁入區）；
        near：離它 rmin～rmax m；away：離這些點至少 gap m；check(x, y)：其他條件。找不到就放寬距離再試"""
        x0, x1, y0, y1 = self.area
        for tries in range(4000):
            lo, hi = (rmin, rmax) if tries < 3000 else (rmin * 0.5, rmax * 1.5)
            if near is not None:
                a, r = self.rng.uniform(0, 2 * math.pi), self.rng.uniform(lo, hi)
                x, y = near[0] + r * math.cos(a), near[1] + r * math.sin(a)
            else:
                x, y = self.rng.uniform(x0 + 3, x1 - 3), self.rng.uniform(y0 + 3, y1 - 3)
            if not (x0 + 3 <= x <= x1 - 3 and y0 + 3 <= y <= y1 - 3):
                continue
            if obstacles and any(k[0] <= x <= k[1] and k[2] <= y <= k[3] for k in self.keep_out):
                continue
            if platform and forbidden_zone(self.zones, x, y, platform) is not None:
                continue
            if any(math.dist((x, y), q) < gap for q in away):
                continue
            if check is not None and not check(x, y):
                continue
            return round(x, 1), round(y, 1)
        raise RuntimeError(f"找不到隨機任務點（near {near}, {rmin}～{rmax} m）")

    def spot_in_zone(self, zid):
        """這個區域裡隨機一個點（G16：故意放在禁區）"""
        ring = next(r for z, _, r in self.zones if z == zid)
        xs, ys = [p[0] for p in ring], [p[1] for p in ring]
        for _ in range(2000):
            x, y = self.rng.uniform(min(xs) + 1, max(xs) - 1), self.rng.uniform(min(ys) + 0.5, max(ys) - 0.5)
            if in_polygon(x, y, ring):
                return round(x, 1), round(y, 1)
        raise RuntimeError(f"{zid} 裡找不到點")

    # ---------- 假身體、動畫的紀錄 ----------
    def state_on(self, vid):
        x, y = self.positions()[vid]
        dog = self.env.is_dog(vid)
        speed = self.g.get("body_speed", {}).get("dog" if dog else "uav", 1.0)
        fields = fill(self.cfg["messages"]["robot_state"], dict(id=vid, x=float(x), y=float(y)))
        self.run.send("body", vid=vid, x=float(x), y=float(y), speed=float(speed), platform="dog" if dog else "uav",
                      fields=fields, **self.run.topic("robot_state", vid))
        self.plan["vehicles"][str(vid)] = {"name": self.env.name(vid), "platform": "dog" if dog else "uav",
                                           "speed": speed}

    def g22(self, code, only_d, d, caps, GROUND, dogs):
        """G22A／G22B（2026-12-16）：all-or-nothing 的兩個角色 front、rear（distinct），d（只有它有 special 能力）拿 front 走在路上時，
        來一個只有 d 能做的 P0 → d 改做 P0。
          G22A（front 只要地面能力）：front 在 group_recovery_timeout 10 s 內由第三隻狗接走（不能是拿 rear 的）
          G22B（front 也要 special 能力，只有 d 能做）：front 仍由 d 得標（排在 P0 後面；有得標者就不算沒人接），做完 P0 回來做
        兩者都要：rear 一直由原本那隻拿著（沒被打斷）、front／rear 沒被關閉（整組沒取消）、沒有 fallback_request"""
        run, env = self.run, self.env
        inc = self.incident_name("g22b" if only_d else "g22a")
        dx, dy = self.here(d)
        other = [v for v in dogs if v != d]
        ox, oy = self.here(other[0])
        f_caps = caps if only_d else GROUND
        # 擺法要讓 front 明確是 d 的、rear 明確是 other[0] 的（2026-12-16 第一次：front 放在 d 旁 20～35 m 的隨機點，剛好也離
        # dog1 近，CBBA 加上 distinct 選了對調的分法，情境沒佈置起來）：front 離 d 10～15 m、其他狗都比 d 遠 10 m 以上；rear 同理
        pos = {v: self.here(v) for v in dogs}

        def closest(owner, margin=10.0):
            return lambda x, y: all(math.dist((x, y), pos[v]) >= math.dist((x, y), pos[owner]) + margin
                                    for v in dogs if v != owner)
        def pick(owner, near, away=()):
            for margin in (10.0, 5.0, 2.0):      # 狗擠在一起時找不到：放寬差距（spot 找不到會丟例外）
                try:
                    return self.spot(2, near=near, rmin=10, rmax=15, check=closest(owner, margin), away=away, gap=8.0)
                except RuntimeError:
                    continue
            return self.spot(2, near=near, rmin=10, rmax=15, away=away, gap=8.0)
        p_front = pick(d, (dx, dy))
        p_rear = pick(other[0], (ox, oy), away=[p_front])
        front = self.inject(inc, "front", 0, 2, 2, f_caps, *p_front, priority=2, all_or_nothing=True, distinct=0b11)
        rear = self.inject(inc, "rear", 1, 2, 2, GROUND, *p_rear, priority=2, all_or_nothing=True, distinct=0b11)
        hf, _ = self.wait_holder(front, 15)
        hr, _ = self.wait_holder(rear, 15)
        t_sw = h2 = t_back = None
        rear_kept = front_open = no_fb = False
        lat = None
        if hf == d and hr not in (None, d):
            run.sleep(3.0)                                   # 整組已提交、兩隻都在路上
            hx, hy = self.here(d)
            self.note(f"{code}: urgent P0 (needs special capability) while {env.name(d)} holds group role front", vehicle=d)
            t0 = time.time()
            # G22A：P0 的執行時間 120 s——d 做完 P0 才能回 front，時間折扣讓它對 front 的出價變低，front 由別隻接走才測得到
            # （d 一直對 front 出價、排在 P0 後面是正常的 CBBA；P0 短時 d 可能仍是 front 的最高價，G22A 就驗不到「別台接走」）
            p0 = self.inject(self.incident_name(code.lower() + "_p0"), "urgent_P0", 0, 1, 2, caps,
                             *self.spot(2, near=(hx, hy), rmin=8, rmax=20), priority=0,
                             service_time=30.0 if only_d else 120.0)
            t_sw = run.until(lambda: run.assigned.get(d, (None,))[0] == p0, 10.0)
            if t_sw is not None:
                lat = t_sw - t0
                if not only_d:
                    h2, _ = self.wait_holder(front, 12, exclude=(d,))     # 10 s 恢復期限內別隻接走
                run.sleep(2.0)
                self.finish_role(p0)
                if only_d:
                    t_back = run.until(lambda: run.assigned.get(d, (None,))[0] == front, 20.0)
            # rear：從注入到現在一直是同一隻拿著（history 裡 rear 只出現在 hr）
            rear_kept = run.holders(rear) == [hr] and {u for (t, u, task, _) in run.history if task == rear} == {hr}
            front_open = not self.closed_anywhere(front) and not self.closed_anywhere(rear)
            no_fb = not self.fallback_for(inc)
        unfinished = self.finish_any((front, rear), timeout=20.0)
        if not (hf == d and hr not in (None, d)):
            # 前提沒成立：不要印預設值（第一次印出「組被取消、fallback 有」，其實沒發生）
            self.check(code, "搶走 all-or-nothing 組裡的角色", False,
                       f"情境沒佈置起來：front → {env.name(hf) if hf else '沒人'}、rear → {env.name(hr) if hr else '沒人'}"
                       f"（要 front 給 {env.name(d)}、rear 給別隻），沒測搶占", "setup failed")
            return
        if only_d:
            ok = hf == d and t_sw is not None and t_back is not None and rear_kept and front_open and no_fb and not unfinished
            how = (f"front 由 {env.name(d)} 在做完 P0 後接回" if t_back else "front 沒有回到原本那隻")
        else:
            ok = hf == d and t_sw is not None and h2 not in (None, d, hr) and rear_kept and front_open and no_fb \
                and not unfinished
            how = (f"front 由 {env.name(h2)} 接走" if h2 else "front 10 s 內沒人接走")
        self.check(code, ("搶走 all-or-nothing 組裡的角色：只有原本那台能做 → 有得標者、整組不取消，做完 P0 接回" if only_d else
                          "搶走 all-or-nothing 組裡的角色：別台在 10 s 恢復期限內接走，整組不取消、另一個角色不受影響"),
                   ok,
                   f"front → {env.name(hf) if hf else '沒人'}、rear → {env.name(hr) if hr else '沒人'}；" +
                   (f"{lat:.2f} s 換成 P0；" if lat is not None else "沒換成 P0；") + how +
                   f"；rear {'一直同一隻' if rear_kept else '被打斷或換人'}；組 {'沒被取消' if front_open else '被取消（錯）'}；"
                   f"fallback {'沒有' if no_fb else '有（錯）'}" + (f"；{len(unfinished)} 個沒做完" if unfinished else ""),
                   f"{env.name(d)} preempted for P0; " + ("front stayed with it and resumed" if only_d else
                                                         f"front taken over by {env.name(h2) if h2 else 'nobody'}") +
                   "; group kept", latency=round(lat, 3) if lat is not None else None)

    def special_dog(self):
        """G13 唯一能做 P0、P3 的狗（group.special_dog：機號與多宣告的能力）；設定裡沒有 → None"""
        sp = self.g.get("special_dog") or {}
        return (sp["id"], sp["capability"]) if sp.get("id") in self.env.dogs else None

    def home_arg(self, vid):
        """返航點固定在出發點（起降板、充電樁）：斷線重開時不會變成重開的地方（2026-11-22，場景三的 G17 發現）"""
        x, y = self.positions()[vid]
        return f" -p 'home_position:=[{float(x)}, {float(y)}, 0.0]'"

    def start_node(self, vid):
        sp = self.special_dog()
        if sp and vid == sp[0]:
            # 多宣告一個能力（其他狗沒有）：要求這個能力的任務只有它能做
            c = self.cfg["comm"]
            cmd = c["dog_start"].format(id=vid, ns=self.env.ns(vid)) + self.g.get("dog_params", "")
            cmd += "".join(f" -p {k}:={v}" for k, v in getattr(self.env, "node_params", []))
            if "registry_dir" not in cmd:   # 有註冊表時能力照 fleet.yaml（dog3 宣告了 manipulator），參數不用給
                cmd += f" -p 'capabilities:=[mobility_ground, rgb_camera, {sp[1]}]'"
            cmd += self.home_arg(vid)
            self.env.exec(self.env.uav(vid), "exec " + cmd, detach=True,
                          log=f"{self.run.cout}/node_{self.env.name(vid)}.log")
            return None
        if self.env.is_dog(vid):
            # 狗：comm 的 dog_start（cbba_v60.yaml）＋ group 的速度（dog_params，2026-11-19：3 m/s）
            cmd = self.cfg["comm"]["dog_start"].format(id=vid, ns=self.env.ns(vid)) + self.g.get("dog_params", "")
            cmd += "".join(f" -p {k}:={v}" for k, v in getattr(self.env, "node_params", []))
            cmd += self.home_arg(vid)
            self.env.exec(self.env.uav(vid), "exec " + cmd, detach=True,
                          log=f"{self.run.cout}/node_{self.env.name(vid)}.log")
            return None
        if "uav_start" not in self.g:
            return super().start_node(vid)
        # 無人機：group 的 uav_start（速度 5 m/s，2026-11-19；其他照預設），不用 comm 的 max_bundle 5
        cmd = self.g["uav_start"].format(id=vid, ns=self.env.ns(vid))
        cmd += "".join(f" -p {k}:={v}" for k, v in getattr(self.env, "node_params", []))
        cmd += self.home_arg(vid)
        self.env.exec(self.env.uav(vid), "exec " + cmd, detach=True, log=f"{self.run.cout}/node_{self.env.name(vid)}.log")

    def here(self, vid):
        """假身體目前的位置（還沒有位置事件時用設定的出生點）"""
        p = self.run.positions.get(vid)
        return (p[0], p[1]) if p else tuple(self.positions()[vid])

    def note(self, text, **kw):
        self.run.send("note", text=text, **kw)

    def segment(self, code, title, expected=""):
        """開始一段（影片的段落；2026-11-22 起一個場景一段）；expected：影片顯示的「預期」（英文，容器沒有中文字型）"""
        now = time.time()
        if self.plan["segments"]:
            self.plan["segments"][-1].setdefault("t1", now)
        self.plan["segments"].append({"id": code, "title": title, "expected": expected, "t0": now})
        self.note(f"{code} {title}", segment=code)

    # 三個場景（2026-11-22 使用者：用三種場景驗證全部項目，一個場景是一次連續的模擬，不是每項做完再剪成影片）
    # 2026-11-23 L5＋L6 C 批：偵測改走 event_manager（取代假 Planner）；加 EP1、EP2（事件依有效進度聚合）、E6（2-1 案例 6），
    # 場景四是 2-1 階段 1 的案例 3、5、9
    SCENE_CODES = {
        "S1": ["G0", "G14", "G14D", "G8", "G4", "E6", "G1", "G3", "G2", "G6", "EP1", "G20", "G18", "G15", "G15R", "G19"],
        "S2": ["G12", "G5", "G7", "G9", "EP2", "G10", "G11"],
        "S3": ["G16", "G17", "G13", "G22A", "G22B", "G21A", "G21B"],
        "S4": ["E3", "E5", "E9"],
    }

    def scene_wanted(self, sid):
        return not self.only or sid in self.only or any(c in self.only for c in self.SCENE_CODES[sid])

    def scene_start(self, sid, title, expected):
        """場景開始：假身體放回出發點（和 Gazebo yard 一樣），之後整個場景連續跑、不再重設"""
        self.scene = sid
        self.reset_bodies([v for v in self.env.ids if v not in self.offline])
        self.segment(sid, title, expected)
        self.plan.setdefault("scenes", {})[sid] = {"title": title, "codes": self.SCENE_CODES[sid]}

    def check(self, code, name, ok, detail, evidence="", **metrics):
        """一個檢查點：寫進報告；影片在右下顯示證據（英文）、場景標題列計數"""
        status = "PASS" if ok else "FAIL"
        self.res.add(code, name, status, detail, **metrics)
        self.plan.setdefault("checkpoints", []).append({"code": code, "status": status, "t": time.time(),
                                                        "scene": getattr(self, "scene", "")})
        self.note(f"{code} {status}" + (f": {evidence}" if evidence else ""), key=getattr(self, "scene", code))
        return ok

    def waiting_for(self, vid, step):
        """這台 teammates 裡 step 的 gate 還沒滿足的條件（例如 "role 0: target_localized"、"sync front_rear: role 2"）"""
        msg, _ = self.run.teammates.get(vid, ({}, 0))
        for g in msg.get("gates") or []:
            if g.get("step_index") == step:
                return list(g.get("waiting_for") or [])
        return []

    def wait_near(self, vid, x, y, timeout, r=1.5):
        return self.run.until(lambda: math.dist(self.here(vid), (x, y)) <= r, timeout)

    def approve_incident(self, incident, approve=True, note=""):
        """值班對整個事件核准／拒絕（/gcs/approve_task 的 incident_id）；回傳 (ok, {角色: task_id})"""
        req = (f"{{incident_id: '{incident}', approve: {str(approve).lower()}, operator_name: 'itest_op', "
               f"note: '{note}'}}")
        r = self.env.exec(self.gcs, "ros2 service call /gcs/approve_task swarm_interfaces/srv/ApproveTask " + shlex.quote(req))
        ok = "ok=True" in r.stdout
        aids = [int(x) for x in re.findall(r"\d+", (re.search(r"approval_ids=\[([^\]]*)\]", r.stdout) or [None, ""])[1])]
        tids = [int(x) for x in re.findall(r"\d+", (re.search(r"task_ids=\[([^\]]*)\]", r.stdout) or [None, ""])[1])]
        out = {}
        for aid, tid in zip(aids, tids):
            info = self.pending_approval.pop(aid, None)
            if info and tid:
                out[info["role"]] = tid
                self.remember(tid, info["incident"], info["role"], info["x"], info["y"], info["priority"], info["platform"],
                              info["optional"], info["precedence"])
        return ok, out

    def key(self, code, evidence):
        """關鍵狀態改變（影片在這裡停 1.5 s，顯示 PASS／FAIL 與這段證據；英文）"""
        self.note(evidence, key=code)

    def timer(self, label, limit=""):
        """影片從這裡開始顯示計時器（例如斷線後經過幾秒）；limit：旁邊顯示的期限（〈CBBA G0～G21〉第 4、5 頁）"""
        self.note(label, timer=label, limit=limit)

    def hold(self, vid, on):
        self.run.send("body_hold", vid=vid, hold=bool(on))

    def set_mode(self, vid, mode):
        """robot_state 的 mode：0 AUTO、1 MANUAL（cbba_node 不出價、手上的任務釋放）"""
        self.run.send("body_mode", vid=vid, mode=int(mode))

    def wait_holder(self, tid, timeout, exclude=()):
        return super().wait_holder(tid, timeout, exclude=tuple(exclude) + tuple(self.offline))

    def wait_arrived(self, vid, tid, timeout):
        return self.run.until(lambda: (vid, tid) in self.run.arrived, timeout)

    def crash(self, vid):
        """模擬斷線、當機：停掉 cbba_node，假身體停在原地"""
        self.stop_node(vid)
        self.hold(vid, True)
        self.offline.add(vid)
        self.note(f"{self.env.name(vid)} offline (cbba_node stopped)", vehicle=vid, event="offline")
        return time.time()

    def revive(self, vid, timeout=20.0):
        since = time.time()
        self.hold(vid, False)
        self.start_node(vid)
        self.offline.discard(vid)
        ok = self.run.until(lambda: any(u == vid and t >= since for (t, u, _, _) in self.run.history), timeout)
        self.note(f"{self.env.name(vid)} back online", vehicle=vid, event="online")
        return ok

    def report(self, vid, tid, success, **extra):
        """假身體的回報（2026-11-20，〈CBBA G0～G21〉ros_bridge 項）：成功時帶做完幾步（spec 的 steps 數）、最後位置；
        extra：其他 TaskResult 欄位（G19 的附件、findings_uri）"""
        _, ver, _ = self.run.assigned.get(vid, (None, None, None))
        fields = fill(self.cfg["messages"]["result_success" if success else "result_failure"],
                      dict(task_id=tid, version=ver if ver is not None else 0))
        if success:
            msg = self.assigned_msg(vid, tid)
            steps = self.spec_field(msg.get("spec") if msg else "", "steps")
            x, y = self.here(vid)
            fields.update(completed_steps=len(steps) if isinstance(steps, list) else 0, final_position_valid=True,
                          final_position={"x": float(x), "y": float(y), "z": 0.0})
        fields.update(extra)
        return self.run.publish("result", vid, fields)

    @staticmethod
    def read_echo(path):
        """ros2 topic echo 的 YAML（用 --- 分開）→ [(最上層的 {欄位: 值}, 原文)]"""
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                docs = f.read().split("---")
        except OSError:
            return []
        out = []
        for d in docs:
            top = {}
            for line in d.splitlines():
                k, sep, v = line.partition(":")
                if sep and v.strip() and not line.startswith((" ", "-")):
                    top[k.strip()] = v.strip().strip("'\"")
            if top:
                out.append((top, d))
        return out

    def wait_echo(self, path, pred, timeout):
        """等到 echo 檔有一則 pred(欄位, 原文) 成立；回傳 (時刻, (欄位, 原文)) 或 (None, None)"""
        found = []

        def seen():
            found[:] = [doc for doc in self.read_echo(path) if pred(*doc)]
            return bool(found)
        t = self.run.until(seen, timeout)
        return (t, found[-1]) if t else (None, None)

    def reset_bodies(self, vids):
        """把假身體放回出發點（起降點、充電樁）：靠位置設計的項目（G17）先重設，前面的項目走到哪裡都不影響"""
        for vid in vids:
            self.state_on(vid)
        self.run.sleep(2.0)

    def finish_any(self, tids, timeout=15.0):
        """這幾個任務照實際被拿到的順序做完（搶占之後順序不一定，G21A）；回傳沒做完的"""
        left = set(tids)
        while left:
            found = []

            def held():
                found[:] = [t for t in left if self.run.holders(t)]
                return bool(found)
            if self.run.until(held, timeout) is None:
                break
            self.finish_role(found[0])
            left.discard(found[0])
        return left

    def finish_role(self, tid, timeout=60.0, started=False, hold_timeout=10.0):
        """目前持有者走到任務點後回報完成（動畫看得到做完）；回傳持有者。
        started：先回報到場、開始執行（task_progress 的 arrived、started；event_manager 的事件經過 ON_SITE、EXECUTING），
        等閘道的 assignments 帶出去（約 1 s）再回報完成；hold_timeout：等有人拿到的時間"""
        h, _ = self.wait_holder(tid, hold_timeout)
        if h is None:
            return None
        self.wait_arrived(h, tid, timeout)
        if started:
            self.progress(h, tid, 4, 1, ["arrived", "started"])
            self.run.sleep(1.2)
        self.report(h, tid, True)
        self.wait_released(h, tid, 5.0)
        return h

    @staticmethod
    def task_name(tid):
        """cbba_node log 裡的任務名稱：版本 4 是 建立者.世代.流水號（十六進位）"""
        return f"{(tid >> 48) & 0xFFFF:04X}.{(tid >> 32) & 0xFFFF:04X}.{tid & 0xFFFFFFFF:08X}"

    def bids_at(self, tid, t_until):
        """各台 cbba_node 的出價表（log）在 t_until 之前最後一行（跳過 locked：正式指派後別台都是 0）：機號 -> (出價, 原因)"""
        name = self.task_name(tid)
        pat = re.compile(r"\[(\d+\.\d+)\].*?出價表 task=" + re.escape(name) + r" .*?agent=(\d+) bid=(\S+) why=(\S+)")
        out = {}
        for vid in self.env.ids:
            path = os.path.join(self.run.out, f"node_{self.env.name(vid)}.log")
            try:
                with open(path, encoding="utf-8", errors="replace") as f:
                    for line in f:
                        m = pat.search(line)
                        if m and float(m.group(1)) <= t_until and m.group(4) != "locked":
                            out[int(m.group(2))] = (float(m.group(3)), m.group(4))
            except OSError:
                pass
        return out

    def winner_bid_at(self, tid, vid, t_until):
        """t_until 之前，各台出價表回報 vid 是得標者時的得標出價（最後一筆）。各台的出價表只在自己的出價或原因改變時才印，
        得標者後來的出價要看別台回報的 winner_bid（2026-11-22，G8：uav1、uav2 互相加價 0.1，得標者自己的 log 只有第一筆）"""
        name = self.task_name(tid)
        pat = re.compile(r"\[(\d+\.\d+)\].*?出價表 task=" + re.escape(name) + r" .*?winner=(\d+) winner_bid=(\S+)")
        best = (0.0, None)
        for v in self.env.ids:
            try:
                with open(os.path.join(self.run.out, f"node_{self.env.name(v)}.log"), encoding="utf-8",
                          errors="replace") as f:
                    for line in f:
                        m = pat.search(line)
                        if m and int(m.group(2)) == vid and float(m.group(1)) <= t_until and float(m.group(1)) >= best[0]:
                            best = (float(m.group(1)), float(m.group(3)))
            except OSError:
                pass
        return best[1]

    # ---------- 偵測（G14、G15，2026-11-17；11-23 起由 event_manager 規劃）----------
    def detect(self, vid, detector, label, x, y, track_id, score=0.92, det=None, shown=None, attrs=None, note=True):
        """機器人的偵測器發 detection（cbba_node 補 agent_id、流水號，送 DETECTION 給閘道）。
        det：動畫用的偵測編號（之後可以移動、標成誤報）；shown：畫面上的名稱（預設 label）；
        attrs：Detection.attrs（JSON；event_manager 讀證據的 snapshot_uri 等）"""
        fields = {"detector": detector, "source": f"{self.env.name(vid)}/camera", "label": label, "score": score,
                  "track_id": int(track_id), "position_valid": True, "position": {"x": float(x), "y": float(y), "z": 0.0},
                  "attrs": json.dumps(attrs or {}, separators=(",", ":"))}
        self.run.publish("detection", vid, fields)
        if note:
            self.note(f"{self.env.name(vid)} detects {shown or label}", event="detection", vehicle=vid, x=float(x),
                      y=float(y), label=shown or label, det=det or f"{vid}:{track_id}")

    def detect_stream(self, streams, seconds, hz=2.0):
        """偵測器的串流（L5＋L6 C 批）：event_manager 要「分數 ≥ theta_on 持續 min_duration_s」才派遣、超過 1 s 沒有新偵測就
        開始遺忘，只送一筆撐不住。streams：[(vid, detector, label, x, y, track_id, {detect 的其他參數})]，同時送；
        每 1/hz 秒各一筆、共 seconds 秒（頭尾都送：2 Hz、1 s = 3 筆）；回傳第一筆的時刻"""
        n = int(round(seconds * hz)) + 1
        t0 = time.time()
        for k in range(n):
            for vid, detector, label, x, y, track, kw in streams:
                self.detect(vid, detector, label, x, y, track, note=(k == 0), **kw)
            if k < n - 1:
                self.run.sleep(1.0 / hz)
        return t0

    def det_status(self, det, status, text):
        """動畫：偵測的狀態（rejected = 誤報被拒絕，畫面上標 3 s 後消失）"""
        self.note(text, event="det_status", det=det, status=status)

    def walk_target(self, det, a, b, seconds=4.0, step=0.25):
        """動畫：目標從 a 走到 b（入侵者移動；測試照時間發位置給動畫，不影響 CBBA）"""
        n = max(1, int(seconds / step))
        for k in range(1, n + 1):
            x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
            self.note("", event="det_move", det=det, x=round(x, 2), y=round(y, 2))
            self.run.sleep(step)

    def read_detections(self):
        """閘道的 /gcs/detections（ros2 topic echo 的 YAML）：[{agent_id, label, seq, x, y, received}]"""
        try:
            with open(self.detection_file, encoding="utf-8", errors="replace") as f:
                docs = f.read().split("---")
        except OSError:
            return []
        out = []
        for d in docs:
            a = re.search(r"^agent_id: (\d+)", d, re.M)
            lab = re.search(r"^label: (.+)$", d, re.M)
            seq = re.search(r"^detection_seq: (\d+)", d, re.M)
            pos = re.search(r"^position:\s*\n\s+x: (\S+)\s*\n\s+y: (\S+)", d, re.M)
            rec = re.search(r"^received:\s*\n\s+sec: (\d+)\s*\n\s+nanosec: (\d+)", d, re.M)
            if a and lab:
                out.append({"agent_id": int(a.group(1)), "label": lab.group(1).strip().strip("'\""),
                            "seq": int(seq.group(1)) if seq else 0,
                            "x": float(pos.group(1)) if pos else None, "y": float(pos.group(2)) if pos else None,
                            "received": int(rec.group(1)) + int(rec.group(2)) * 1e-9 if rec else None})
        return out

    def wait_detection(self, vid, label, since, timeout):
        found = []

        def seen():
            found[:] = [d for d in self.read_detections() if d["agent_id"] == vid and d["label"] == label and
                        (d["received"] is None or d["received"] >= since - 1.0)]
            return bool(found)
        t = self.run.until(seen, timeout)
        return (t, found[-1]) if t else (None, None)

    # 寫死的假規劃器（TEMPLATES、plan_from_detection）2026-11-23 拿掉：偵測改走 event_manager（L5＋L6 C 批），
    # 範本在 site-config/yard/event_rules.yaml（swarm_events 的 test_expander 確認展開結果和原本的範本一樣）

    def assigned_msg(self, vid, tid):
        """這台最近一則 current_task（tid）的完整訊息"""
        for e in reversed(self.run.events):
            if e["kind"] == "assigned" and e.get("uav") == vid and e["msg"].get("task_id") == tid:
                return e["msg"]
        return None

    def fallback_for(self, inc):
        """這個事件的 fallback_request 有沒有出現（ros2 topic echo 的檔案）"""
        return self.file_has(self.fallback_file, f"incident_id: {inc}")

    def closed_anywhere(self, tid):
        return any(tid in c for c in self.run.closed.values())

    def gcs_log_has(self, *needles):
        return self.file_has(os.path.join(self.run.out, "node_gcs.log"), *needles)

    def positions(self):
        # yard 座標（2026-11-19）：無人機在起降點、狗在充電樁（group.uav_positions、dog_positions）
        pos = super().positions()
        pos.update({int(k): v for k, v in self.g.get("uav_positions", {}).items() if int(k) in self.env.ids})
        pos.update({int(k): v for k, v in self.g.get("dog_positions", {}).items() if int(k) in self.env.dogs})
        return pos

    # ---------- 閘道 ----------
    def start_gateway(self):
        state = f"{self.run.cout}/gw_state"
        cmd = self.g["gateway_start"].format(state_dir=state)
        cmd += "".join(f" -p {k}:={v}" for k, v in getattr(self.env, "node_params", []))
        self.env.exec(self.gcs, f"mkdir -p {state}; exec " + cmd, detach=True, log=f"{self.run.cout}/node_gcs.log")
        for topic, typ, path in (("/gcs/incident_updates", "swarm_interfaces/msg/IncidentState", self.incident_file),
                                 ("/gcs/fallback_request", "swarm_interfaces/msg/FallbackRequest", self.fallback_file),
                                 ("/gcs/detections", "swarm_interfaces/msg/Detection", self.detection_file),
                                 ("/gcs/approvals", "swarm_interfaces/msg/ApprovalState", self.approval_file),
                                 ("/gcs/task_reports", "swarm_interfaces/msg/TaskReport", self.report_file),
                                 ("/gcs/task_orphaned", "swarm_interfaces/msg/TaskOrphaned", self.orphan_file),
                                 ("/gcs/incident_evidence", "swarm_interfaces/msg/IncidentEvidence", self.evidence_file),
                                 ("/gcs/incidents", "swarm_interfaces/msg/EventIncident", self.incidents_file),
                                 ("/gcs/operator_notices", "std_msgs/msg/String", self.notices_file)):
            self.env.exec(self.gcs, f"exec ros2 topic echo {topic} {typ}", detach=True,
                          log=self.env.to_container(path))
        # L5＋L6 C 批（2026-11-23）：event_manager（取代原本的假 Planner）＋假 VLM
        ev_state = f"{self.run.cout}/ev_state"
        self.env.exec(self.gcs, f"mkdir -p {ev_state}; exec " + self.g["events_start"].format(state_dir=ev_state),
                      detach=True, log=f"{self.run.cout}/node_events.log")
        self.env.exec(self.gcs, "exec " + self.g["vlm_start"].format(repo=self.env.repo,
                                                                     overrides=self.env.to_container(self.vlm_file)),
                      detach=True, log=f"{self.run.cout}/fake_vlm.log")

    def stop_gateway(self):
        self.env.pkill(self.gcs, self.g["gateway_stop_pattern"])
        self.env.pkill(self.gcs, self.g["events_stop_pattern"])
        self.env.pkill(self.gcs, self.g["vlm_stop_pattern"])
        self.env.pkill(self.gcs, self.g["echo_pattern"])

    # ---------- event_manager（L5＋L6 C 批，2026-11-23）----------
    def set_vlm(self, table):
        """假 VLM 的回覆表（事件類型 → {verdict, confidence}；"*" 是其他）：fake_vlm.py 每次收到請求都重讀"""
        with open(self.vlm_file, "w", encoding="utf-8") as f:
            json.dump(table, f)

    def set_approval_types(self, types):
        """event_manager 的 approval_event_types（這些事件類型的派遣要值班核准）；空的給 ['none']（參數要維持字串陣列）"""
        v = "[" + ", ".join(f"'{t}'" for t in (types or ["none"])) + "]"
        self.env.exec(self.gcs, "ros2 param set /gcs/gcs_event_manager approval_event_types " + shlex.quote(v))

    def read_incidents(self):
        """/gcs/incidents（EventIncident，ros2 topic echo 的 YAML）→ [每一則的 dict]，照時間順序"""
        try:
            with open(self.incidents_file, encoding="utf-8", errors="replace") as f:
                docs = f.read().split("\n---")
        except OSError:
            return []
        out = []
        for d in docs:
            try:
                doc = yaml.safe_load(d)
            except yaml.YAMLError:
                continue   # 寫到一半的最後一則
            if isinstance(doc, dict) and doc.get("event_id"):
                doc["event_id"] = str(doc["event_id"])
                out.append(doc)
        return out

    def events_now(self):
        """每個事件最新的一則：{event_id: dict}"""
        out = {}
        for d in self.read_incidents():
            out[d["event_id"]] = d
        return out

    def wait_event(self, pred, timeout):
        """等到有事件（最新的一則）pred 成立；回傳那一則或 None"""
        found = []

        def seen():
            found[:] = [d for d in self.events_now().values() if pred(d)]
            return bool(found)
        self.run.until(seen, timeout, step=0.2)
        return found[0] if found else None

    def event(self, eid):
        return self.events_now().get(eid)

    def event_roles(self, eid):
        """事件目前的角色 → task_id（還沒注入、等核准的是 0）"""
        d = self.event(eid) or {}
        return {str(r): int(t) for r, t in zip(d.get("roles") or [], d.get("task_ids") or [])}

    def wait_event_roles(self, eid, timeout, count=None):
        """等到事件的角色都有 task_id（count：角色數）；回傳 {角色: task_id}（沒等到回傳目前的）"""
        def ready():
            r = self.event_roles(eid)
            return r and all(r.values()) and (count is None or len(r) == count)
        self.run.until(ready, timeout, step=0.2)
        return self.event_roles(eid)

    def event_states(self, eid):
        """事件經過的狀態（照順序，連續相同的合併）：[(狀態, 原因)]"""
        out = []
        for d in self.read_incidents():
            if d["event_id"] == eid and (not out or out[-1][0] != d.get("state")):
                out.append((d.get("state"), str(d.get("reason") or "")))
        return out

    @staticmethod
    def in_order(seq, wanted):
        """wanted 依序出現在 seq 裡（中間可以有別的）"""
        it = iter(seq)
        return all(any(x == w for x in it) for w in wanted)

    def wait_event_state(self, eid, states, timeout):
        return self.run.until(lambda: (self.event(eid) or {}).get("state") in states, timeout, step=0.2)

    def review_and_resolve(self, eid, timeout):
        """2026-11-25：安全事件的必要角色都完成後是 AWAITING_REVIEW（等值班看照片）；測試當值班按「確認完成」→ RESOLVED。
        回傳 None = 時限內沒有到 AWAITING_REVIEW／RESOLVED"""
        if self.wait_event_state(eid, ("AWAITING_REVIEW", "RESOLVED"), timeout) is None:
            return None
        if (self.event(eid) or {}).get("state") == "AWAITING_REVIEW":
            self.resolve_event(eid, False, "itest: photos checked")
        return self.wait_event_state(eid, ("RESOLVED",), 5)

    def resolve_event(self, eid, false_alarm, note=""):
        req = f"{{event_id: '{eid}', false_alarm: {str(false_alarm).lower()}, operator_name: 'itest_op', note: '{note}'}}"
        r = self.env.exec(self.gcs, "ros2 service call /gcs/resolve_incident swarm_interfaces/srv/ResolveIncident " +
                          shlex.quote(req))
        return "ok=True" in r.stdout

    def track_roles(self, eid, roles):
        """動畫要畫的任務（event_manager 注入的角色）：位置照最新的 current_task 或 task_announced"""
        for role, tid in roles.items():
            if not tid:
                continue
            msg = None
            for e in reversed(self.run.events):
                if e["kind"] in ("assigned", "announced") and e["msg"].get("task_id") == tid:
                    msg = e["msg"]
                    break
            if msg is None:
                continue
            pos = msg.get("position") or {}
            self.remember(tid, eid, role, float(pos.get("x", 0.0)), float(pos.get("y", 0.0)), msg.get("priority", 0),
                          msg.get("platform", 0), bool(msg.get("optional", False)))

    @staticmethod
    def spec_field(spec, key):
        """current_task.spec（JSON）最上層的欄位；不是 JSON、沒有這個欄位 → None"""
        try:
            doc = json.loads(spec or "")
        except ValueError:
            return None
        return doc.get(key) if isinstance(doc, dict) else None

    @staticmethod
    def fill_go_to(spec, x, y):
        """假 Planner 的展開（2026-11-19，〈CBBA G0～G21〉P1）：沒寫 location 的 go_to 填上這個角色的任務點（觀察點）。
        閘道開了 TaskSpec 檢查（registry_dir）之後，go_to 沒有 location 會被擋（LOCATION_MISSING）——真的規劃器本來就該寫"""
        if not spec:
            return spec
        doc = json.loads(spec)
        for step in doc.get("steps", []):
            if step.get("action") == "go_to" and "location" not in step:
                step["location"] = {"x": round(float(x), 2), "y": round(float(y), 2), "z": 0.0}
        return json.dumps(doc, ensure_ascii=False)

    def inject(self, incident, role, index, count, platform, caps, x, y, spec="", precedence=0, all_or_nothing=False,
               distinct=0, fallback="", sync_window=0, optional=False, revision=1, incident_revision=0, want=None,
               priority=0, skip_satisfies=False, forbidden=False, expect_reject=False, value=100.0, service_time=30.0,
               can_preempt=0, preempt_margin=0, requires_approval=False, extra=""):
        """回傳 task_id；want = "revised" 時要求回應是改版（InjectTask 的 revision 和 duplicate 判斷）。
        注入前檢查（preflight，2026-11-19）：任務點落在這個平台不能進的區域 → 移到最近的安全錨點（記 note）；
        forbidden = True（G16 的禁區錨點）時不移。expect_reject = True：預期閘道拒絕，回傳 None（拒絕原因在 self.last_reject）。
        要核准（requires_approval，G18）：閘道回 waiting_approval、還沒建任務 → 回傳 0，核准單號在 self.last_inject["approval_id"]。
        extra：InjectTask 其他欄位（YAML 片段，例如證據的 URI，G19）"""
        if not forbidden:
            zid = forbidden_zone(self.zones, x, y, platform)
            if zid is not None:
                nx, ny = safe_anchor(self.zones, x, y, platform)
                self.note(f"preflight: {role} ({x:.1f}, {y:.1f}) is in {zid} -> safe anchor ({nx:.1f}, {ny:.1f})")
                x, y = nx, ny
        spec = self.fill_go_to(spec, x, y)
        req = (f"{{incident_id: '{incident}', role: '{role}', revision: {revision}, incident_revision: {incident_revision}, "
               f"platform: {platform}, "
               f"required_capabilities: {json.dumps(caps)}, priority: {priority}, position: {{x: {x}, y: {y}, z: 0.0}}, "
               f"value: {float(value)}, service_time_s: {float(service_time)}, can_preempt: {can_preempt}, "
               f"preempt_margin_pct: {preempt_margin}, requires_approval: {str(requires_approval).lower()}, "
               f"role_index: {index}, role_count: {count}, optional: {str(optional).lower()}, "
               f"precedence: {precedence}, all_or_nothing: {str(all_or_nothing).lower()}, skip_satisfies: {str(skip_satisfies).lower()}, "
               f"distinct_agent_set: {distinct}, "
               f"fallback_template: '{fallback}', sync_window_s: {sync_window}, spec: '{spec}'{extra}}}")
        r = self.env.exec(self.gcs, "ros2 service call /gcs/inject_task swarm_interfaces/srv/InjectTask " + shlex.quote(req))
        m = re.search(r"task_id=(\d+)", r.stdout)
        if expect_reject:
            why = re.search(r"reason='([^']*)'", r.stdout)
            self.last_reject = why.group(1) if why else r.stdout.strip()[-300:]
            if "accepted=True" in r.stdout:
                raise RuntimeError(f"預期閘道拒絕，卻接受了（{incident}/{role}）")
            return None
        if not m or "accepted=True" not in r.stdout:
            raise RuntimeError(f"inject_task 失敗（{incident}/{role}）：{r.stdout.strip()[-300:]} {r.stderr.strip()[-200:]}")
        if want == "revised" and (f"revision={revision}" not in r.stdout or "duplicate=True" in r.stdout):
            raise RuntimeError(f"inject_task 沒有改版（{incident}/{role} revision {revision}）：{r.stdout.strip()[-300:]}")
        tid = int(m.group(1))
        g = re.search(r"group_id=(\d+)", r.stdout)
        a = re.search(r"approval_id=(\d+)", r.stdout)
        self.last_inject = {"group_id": int(g.group(1)) if g else 0, "duplicate": "duplicate=True" in r.stdout,
                            "waiting_approval": "waiting_approval=True" in r.stdout,
                            "approval_id": int(a.group(1)) if a else 0}
        if self.last_inject["waiting_approval"]:
            self.pending_approval[self.last_inject["approval_id"]] = dict(
                incident=incident, role=role, x=float(x), y=float(y), priority=priority, platform=platform,
                optional=optional, precedence=precedence)
            return 0
        self.remember(tid, incident, role, x, y, priority, platform, optional, precedence)
        return tid

    def remember(self, tid, incident, role, x, y, priority=0, platform=0, optional=False, precedence=0):
        """動畫要畫的任務（group_plan.json）"""
        seg = self.plan["segments"][-1]["id"] if self.plan["segments"] else ""
        self.plan["tasks"].setdefault(str(tid), {"label": role or "P0", "segment": seg, "incident": incident, "priority": priority,
                                                 "platform": platform, "optional": bool(optional), "precedence": precedence,
                                                 "t": time.time()})
        self.plan["tasks"][str(tid)].update(x=float(x), y=float(y))
        # 位置的歷史（2026-11-22：改版會換位置，動畫要照時間畫；原本只記最後一個，改版後的旗子一開始就出現在新位置）
        self.plan["tasks"][str(tid)].setdefault("moves", []).append([time.time(), float(x), float(y)])

    def approve(self, approval_id, approve=True, note=""):
        """值班核准／拒絕（/gcs/approve_task）；回傳 (ok, 注入的 task_id 或 0)"""
        req = (f"{{approval_id: {approval_id}, approve: {str(approve).lower()}, operator_name: 'itest_op', "
               f"note: '{note}'}}")
        r = self.env.exec(self.gcs, "ros2 service call /gcs/approve_task swarm_interfaces/srv/ApproveTask " + shlex.quote(req))
        ok = "ok=True" in r.stdout
        m = re.search(r"task_ids=\[(\d+)", r.stdout)
        tid = int(m.group(1)) if m else 0
        info = self.pending_approval.pop(approval_id, None)
        if ok and tid and info:
            self.remember(tid, info["incident"], info["role"], info["x"], info["y"], info["priority"], info["platform"],
                          info["optional"], info["precedence"])
        return ok, tid

    def assigned_revision(self, vid, tid):
        """這台最近一則 current_task（tid）的 revision；沒有 → None"""
        for e in reversed(self.run.events):
            if e["kind"] == "assigned" and e.get("uav") == vid and e["msg"].get("task_id") == tid:
                return e["msg"].get("revision")
        return None

    def read_fallback(self):
        """fallback_request 的最後一則（ros2 topic echo 的 YAML，用 --- 分開）：{欄位: 值}；沒有 → None"""
        try:
            with open(self.fallback_file, encoding="utf-8", errors="replace") as f:
                docs = [d for d in f.read().split("---") if "fallback_template:" in d]
        except OSError:
            return None
        if not docs:
            return None
        out = {}
        for line in docs[-1].splitlines():
            k, sep, v = line.partition(":")
            if sep and not line.startswith(" ") and not line.startswith("-"):
                out[k.strip()] = v.strip().strip("'")
        return out

    def cancel(self, tids):
        for tid in tids:
            self.env.exec(self.gcs, "ros2 topic pub --once -w 1 /gcs/cancel_task swarm_interfaces/msg/Task " +
                          shlex.quote(f"{{task_id: {tid}}}"))

    def incident_name(self, tag):
        self.k += 1
        return f"itest-{tag}-{int(time.time()) % 100000}-{self.k}"

    # ---------- 查詢 ----------
    def gate(self, vid, step):
        """這台目前 teammates 裡 step 的 gate 狀態（0 OPEN、1 WAITING、2 UNSATISFIABLE）；沒有 → None"""
        msg, _ = self.run.teammates.get(vid, ({}, 0))
        for g in msg.get("gates") or []:
            if g.get("step_index") == step:
                return g.get("state")
        return None

    def wait_gate(self, vid, step, state, timeout):
        return self.run.until(lambda: self.gate(vid, step) == state, timeout)

    def progress(self, vid, tid, phase, step, milestones=()):
        self.run.publish("progress", vid, {"task_id": tid, "phase": phase, "step_index": step,
                                           "milestones": list(milestones)})

    def file_has(self, path, *needles):
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                text = f.read()
        except OSError:
            return False
        return all(n in text for n in needles)

    def wait_file(self, path, needles, timeout):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.file_has(path, *needles):
                return True
            time.sleep(0.2)
        return False

    # ---------- 測試 ----------
    def run_all(self):
        env, run, res = self.env, self.run, self.res
        dogs = sorted(env.dogs)
        uavs = list(env.uav_ids)
        if len(dogs) < 2 or not uavs:
            res.add("G0", "設定", "FAIL", "group 要至少 1 台無人機＋2 隻狗（--dogs 2 以上）")
            return
        ids = env.ids
        for vid in ids:
            self.state_on(vid)
        for vid in ids:
            self.start_node(vid)
        self.start_gateway()
        t = run.until(lambda: all(v in run.assigned for v in ids), self.cfg["comm"]["warmup"] + 15)
        run.sleep(4.0)    # 閘道的 membership_ready（lost_timeout ＋ status_period）、開機同步
        missing = [env.name(v) for v in ids if v not in run.assigned]
        if not env.running(self.gcs, self.g["events_stop_pattern"]):
            missing.append("event_manager（看 node_events.log）")
        res.add("G0", "節點、閘道、event_manager 上線", "PASS" if t and not missing and
                env.running(self.gcs, self.g["gateway_stop_pattern"]) else "FAIL",
                "沒上線：" + "、".join(missing) if missing else f"{len(ids)} 台＋閘道＋event_manager；任務點種子 {self.seed}")
        print(f"  任務點種子 {self.seed}（--seed {self.seed} 重現）")
        if missing:
            return
        GROUND = ["mobility_ground", "rgb_camera"]
        AIR = ["mobility_air", "rgb_camera"]
        g0 = next((r["status"] for r in res.rows if r["code"] == "G0"), "FAIL")
        self.g0 = (g0, f"{len(ids)} agents + gateway online")
        if self.scene_wanted("S1"):
            self.scene1(dogs, uavs, GROUND, AIR)
        if self.scene_wanted("S2"):
            self.scene2(dogs, uavs, GROUND, AIR)
        if self.scene_wanted("S3"):
            self.scene3(dogs, uavs, GROUND, AIR)
        if self.scene_wanted("S4"):
            self.scene4(dogs, uavs)
        self.save_plan()   # 影片在報告寫好之後才畫（main），中途 Ctrl+C 不會丟掉報告

    # =========================================================================
    # 場景一：入侵事件＋火警事件完整閉環（G0、G14、G14D、G8、G4、G1、G3、G2、G6、G20、G18、G15、G15R、G19）
    # =========================================================================
    def scene1(self, dogs, uavs, GROUND, AIR):
        env = self.env
        self.scene_start("S1", "Scene 1  Intrusion + fire: full closed loop",
                         "dog sees a person -> intrusion team (UAV overwatch, 2 dogs front/rear, any-platform observer) -> "
                         "UAV localizes, person moves, plan revised -> done; then UAV sees fire -> bad spec rejected -> "
                         "approval -> a dog verifies, reports with evidence")
        self.plan["checkpoints"] = [{"code": "G0", "status": self.g0[0], "t": time.time(), "scene": "S1"}]
        self.note(f"G0 {self.g0[0]}: {self.g0[1]}", key="S1")
        caps = {"AIR": AIR, "GROUND": GROUND, "ANY": ["rgb_camera"]}

        # ---------- 入侵：偵測串流 → 閘道 → event_manager（L5 事件、L6 範本展開）→ 注入 → CBBA 組隊 ----------
        # 入侵的觸發條件是 restricted 區域、下班時段（event_manager 的上班時段設成空的）：入侵者放在 Z_HV_B，
        # 之後走到 Z_HV_C（兩區的 front／rear 觀察點都不同，G6 看得到改版）
        src = dogs[0]
        # 2026-12-08 起高壓區本身不禁狗：放在 Z_HV_B 裡的禁狗區 Z_NODOG_TB34（入侵的觸發照舊看 Z_HV_B 的 restricted）
        px, py = self.spot_in_zone("Z_NODOG_TB34")
        t_d = time.time()
        self.detect_stream([(src, "person_yolo_v1", "person", px, py, 77, dict(det="intruder", shown="intruder"))], 3.0)
        t_g, det = self.wait_detection(src, "person", t_d, 10)
        if det is None:
            for c in ("G14", "G14D", "G8", "G4", "E6", "G1", "G3", "G2", "G6", "EP1"):
                self.check(c, "入侵事件", False, f"10 s 內閘道沒收到 {env.name(src)} 的偵測")
        else:
            self.intrusion(src, det, px, py, t_d, t_g)
        # ---------- 火警 ----------
        self.fire(dogs, uavs, caps, GROUND)

    def intrusion(self, src, det, px, py, t_d, t_g):
        env, run = self.env, self.run
        pos_ok = det["x"] is not None and math.dist((det["x"], det["y"]), (px, py)) < 0.1
        ev = self.wait_event(lambda d: d.get("event_type") == "perimeter_intrusion" and d.get("rule") ==
                             "perimeter_intrusion" and d.get("state") in ("DISPATCHED", "ON_SITE", "EXECUTING"), 15)
        if ev is None:
            for c in ("G14", "G14D", "G8", "G4", "E6", "G1", "G3", "G2", "G6", "EP1"):
                self.check(c, "入侵事件", False, "15 s 內 event_manager 沒有派 perimeter_intrusion（看 node_events.log）")
            return
        inc = ev["event_id"]
        roles = self.wait_event_roles(inc, 10, count=4)
        self.track_roles(inc, roles)
        # G14D：同一個入侵者的偵測繼續送（2-1 案例 2）→ 還是同一個事件、閘道沒有多注入
        self.detect_stream([(src, "person_yolo_v1", "person", px, py, 77, dict(det="intruder"))], 2.0)
        run.sleep(1.5)
        same = [e for e in self.events_now().values() if e.get("event_type") == "perimeter_intrusion" and
                not e.get("parent")]
        again = self.event(inc) or {}
        dup = len(same) == 1 and again.get("plan_version") == 1 and self.event_roles(inc) == roles
        self.check("G14D", "去重：同一個入侵者的偵測繼續送 → event_manager 還是同一個事件，閘道沒有多注入", dup,
                   f"事件 {inc}（入侵事件共 {len(same)} 個）、plan_version {again.get('plan_version')}、"
                   f"角色任務{'不變' if self.event_roles(inc) == roles else '變了'}",
                   "repeated detections -> same incident, no second injection")
        hold = {r: self.wait_holder(t, 25) for r, t in roles.items()}
        h = {r: v[0] for r, v in hold.items()}
        ha, hf, hr, ho = h.get("aerial_overwatch"), h.get("front"), h.get("rear"), h.get("observer")
        t_team = max((v[1] for v in hold.values() if v[1]), default=None)
        # G4：front／rear 不同的狗
        self.check("G4", "distinct：front、rear 由不同的狗執行", hf is not None and hr is not None and env.is_dog(hf) and
                   env.is_dog(hr) and hf != hr, f"front {env.name(hf) if hf else '無'}、rear {env.name(hr) if hr else '無'}",
                   f"front -> {env.name(hf) if hf else '-'}, rear -> {env.name(hr) if hr else '-'} (different dogs)")
        # G8：限無人機、限狗、不限平台（TDR 出價最高者）
        run.sleep(1.0)
        t_until = (hold["observer"][1] or time.time()) + 0.5
        bids = self.bids_at(roles["observer"], t_until)
        positive = {v: b for v, (b, _) in bids.items() if b > 0}
        win_bid = None
        if ho is not None:
            win_bid = max(x for x in (bids.get(ho, (0.0, ""))[0], self.winner_bid_at(roles["observer"], ho, t_until))
                          if x is not None)
            positive[ho] = win_bid
        best = max(positive.values()) if positive else None
        g8 = (ha is not None and not env.is_dog(ha) and hf is not None and env.is_dog(hf) and hr is not None and
              env.is_dog(hr) and ho is not None and win_bid is not None and best is not None and win_bid >= best - 1e-3)
        self.check("G8", "異質分工：限無人機的給無人機、限狗的給狗、不限平台的由 TDR 出價最高者得標", g8,
                   f"overwatch {env.name(ha) if ha else '無'}、front／rear {env.name(hf) if hf else '無'}／"
                   f"{env.name(hr) if hr else '無'}、observer {env.name(ho) if ho else '無'}（出價 "
                   + "、".join(f"{env.name(v)} {b:.1f}" for v, b in sorted(positive.items())) + "）",
                   f"overwatch -> {env.name(ha) if ha else '-'} (UAV only), observer -> {env.name(ho) if ho else '-'} "
                   f"(highest TDR bid {win_bid if win_bid is None else round(win_bid, 1)})")
        if not (ha and hf and hr and ho):
            for c in ("E6", "G1", "G3", "G2", "G6", "G14", "EP1"):
                self.check(c, "入侵事件", False, "組隊不完整，後面沒辦法驗證")
            return
        tf, tr, ta = roles["front"], roles["rear"], roles["aerial_overwatch"]
        # E6（2-1 案例 6）：入侵者小幅移動（< retarget 3 m）→ 不重新展開、不改版、持有者不變
        sx, sy = self.spot(None, near=(px, py), rmin=1.0, rmax=2.0, obstacles=False,
                           check=lambda x, y: forbidden_zone(self.zones, x, y, 2) == "Z_NODOG_TB34")
        self.note("intruder shuffles 1-2 m")
        self.walk_target("intruder", (px, py), (sx, sy), seconds=1.5)
        self.detect_stream([(src, "person_yolo_v1", "person", sx, sy, 77, dict(det="intruder"))], 2.0)
        run.sleep(2.0)
        e6 = self.event(inc) or {}
        revs = {r: self.assigned_revision(h[r], t) for r, t in roles.items()}
        kept = all(self.run.assigned.get(h[r], (None,))[0] == t for r, t in roles.items())
        self.check("E6", "移動入侵者：小位移（< 3 m）不重新展開、不重新拍賣", e6.get("plan_version") == 1 and
                   all(v == 1 for v in revs.values()) and kept,
                   f"移動 {math.dist((px, py), (sx, sy)):.1f} m；plan_version {e6.get('plan_version')}、角色 revision {revs}、"
                   f"持有者{'不變' if kept else '變了'}", "intruder moved < 3 m: no re-plan, no re-auction")
        px, py = sx, sy
        # G3、G1：先到的狗在會合點等同伴；兩隻都到了還在等 UAV 定位；UAV 定位後一起 OPEN
        run.until(lambda: (hf, tf) in run.arrived or (hr, tr) in run.arrived, 60)
        d1, t1_, d2, t2_ = (hf, tf, hr, tr) if (hf, tf) in run.arrived else (hr, tr, hf, tf)
        self.progress(d1, t1_, 6, 1)
        run.sleep(1.5)
        w1 = self.waiting_for(d1, 1)
        sync_wait = self.gate(d1, 1) == 1 and any(w.startswith("sync") for w in w1)
        self.wait_arrived(d2, t2_, 60)
        self.progress(d2, t2_, 6, 1)
        run.sleep(1.5)
        ws = [self.waiting_for(v, 1) for v in (hf, hr)]
        loc_wait = all(self.gate(v, 1) == 1 for v in (hf, hr)) and \
            all(any("target_localized" in w for w in x) and not any(w.startswith("sync") for w in x) for x in ws)
        self.wait_arrived(ha, ta, 40)
        self.note(f"{env.name(ha)} reports target_localized", vehicle=ha)
        self.progress(ha, ta, 4, 1, ["target_localized"])
        t0 = time.time()
        t_open = run.until(lambda: self.gate(hf, 1) == 0 and self.gate(hr, 1) == 0, 10)
        on_site = (self.event(inc) or {}).get("state")
        self.check("G3", "會合點：先到的狗等同伴，兩隻都到才解除會合的等待", sync_wait and loc_wait,
                   f"{env.name(d1)} 先到時 waiting_for {w1}；兩隻都到後 {ws}",
                   f"{env.name(d1)} waited at the sync point until {env.name(d2)} arrived")
        self.check("G1", "precedence：兩隻狗都到了還在等 UAV 定位，定位後 gate OPEN", loc_wait and t_open is not None,
                   f"定位前 waiting_for {ws}；定位後 " + (f"{t_open - t0:.2f} s 都 OPEN" if t_open else "10 s 內沒有都 OPEN"),
                   f"gates OPEN {t_open - t0:.2f} s after {env.name(ha)} localized" if t_open else "gates did not open",
                   latency=round(t_open - t0, 3) if t_open else None)
        # G2：人移動到 Z_HV_C → UAV 更新事件位置 → 閘道接受、全隊 incident revision 1
        nx, ny = self.spot_in_zone("Z_HV_C")
        self.note("intruder moves", vehicle=ha)
        self.walk_target("intruder", (px, py), (nx, ny))     # 入侵者走到新位置（畫面上看得到），UAV 才回報新位置
        upd = {"task_id": ta, "position_valid": True, "position": {"x": float(nx), "y": float(ny), "z": 0.0},
               "radius": 1.5, "track_id": 88, "declares_localized": True}
        self.note(f"{env.name(ha)} reports the new position -> incident update", vehicle=ha)
        run.publish("incident", ha, upd)
        acc = self.wait_file(self.incident_file, ["incident_revision: 1", f"incident_id: {inc}"], 10)
        rev = run.until(lambda: all(run.teammates.get(v, ({}, 0))[0].get("incident_revision") == 1 for v in (hf, hr)), 10)
        still = self.gate(hf, 1) == 0 and self.gate(hr, 1) == 0
        self.check("G2", "incident：閘道接受 UAV 的更新、全隊 revision 1、定位在新 revision 有效", acc and rev and still,
                   f"incident_updates {'有' if acc else '沒有'}、狗的 revision "
                   f"{[run.teammates.get(v, ({}, 0))[0].get('incident_revision') for v in (hf, hr)]}、gate "
                   f"{[self.gate(v, 1) for v in (hf, hr)]}", "gateway accepted the update: incident revision 1 for the team")
        # G6：event_manager 收到 incident_updates → 依新位置重新展開：front、rear（觀察點跟著目標換區）改版；
        # 空中（追蹤）2026-12-02 起 retarget true（M3 第 4 項：目標的新位置要送到無人機）也改版；observer（retarget false）不改
        revised = run.until(lambda: self.assigned_revision(hf, tf) == 2 and self.assigned_revision(hr, tr) == 2 and
                            self.assigned_revision(ha, ta) == 2, 15)
        others = (self.assigned_revision(ha, ta), self.assigned_revision(ho, roles["observer"]))
        pv = (self.event(inc) or {}).get("plan_version")
        self.check("G6", "event_manager：incident 更新後重新展開，只改版 TaskSpec、位置改了的角色", bool(revised) and
                   others == (2, 1) and pv == 2,
                   f"plan_version {pv}；front／rear revision {self.assigned_revision(hf, tf)}／{self.assigned_revision(hr, tr)}"
                   f"（要 2）、overwatch／observer {others}（要 2／1）", "event_manager re-planned: front/rear/overwatch revised")
        self.track_roles(inc, roles)
        # 完成：狗走到新的觀察點，各角色做完 → 入侵閉環
        for v, t in ((hf, tf), (hr, tr)):
            f = self.plan["tasks"].get(str(t), {})
            self.wait_near(v, f.get("x", 0.0), f.get("y", 0.0), 40)
        for t in roles.values():
            self.finish_role(t, started=True)
        done = run.until(lambda: all(self.closed_anywhere(t) for t in roles.values()), 10)
        resolved = self.review_and_resolve(inc, 10)
        # EP1：事件狀態依有效進度聚合：到場 ON_SITE → 改版後舊進度不算、退回 DISPATCHED → 開始執行 EXECUTING → RESOLVED
        states = self.event_states(inc)
        names = [x for x, _ in states]
        fell_back = any(x == "DISPATCHED" and "舊進度不算" in why for x, why in states)
        self.check("EP1", "事件狀態依有效進度聚合：ON_SITE → 改版後舊進度不算（退回）→ EXECUTING → RESOLVED",
                   self.in_order(names, ["DISPATCHED", "ON_SITE", "DISPATCHED", "EXECUTING", "RESOLVED"]) and fell_back,
                   "狀態 " + " → ".join(names), "incident: DISPATCHED -> ON_SITE -> (revised: back) -> EXECUTING -> RESOLVED")
        self.check("G14", "狗偵測到人 → 閘道 → event_manager 入侵範本 → CBBA 組隊 → 執行完成、事件結案（入侵閉環）",
                   pos_ok and done is not None and resolved is not None,
                   f"來源 {env.name(src)}（位置{'正確' if pos_ok else '不對'}）、偵測到閘道 {t_g - t_d:.2f} s、"
                   + (f"偵測到組隊 {t_team - t_d:.1f} s；" if t_team else "") + ("全部完成" if done else "沒有全部完成") +
                   f"；事件 {inc} {'RESOLVED' if resolved else (self.event(inc) or {}).get('state')}",
                   "intrusion loop closed: detection -> incident -> team -> localize -> revise -> RESOLVED",
                   latency=round(t_team - t_d, 2) if t_team else None)

    def fire(self, dogs, uavs, caps, GROUND):
        env, run = self.env, self.run
        src = uavs[-1]
        sx, sy = self.here(src)
        self.set_approval_types(["fire"])     # 場域政策：火警的派遣要值班核准（G18）
        # 誤報：UAV 看到反光 → event_manager 派火警範本、要核准 → 值班拒絕 → 不建任務、事件 FALSE_ALARM（G18 的拒絕那一半）
        ax_, ay_ = self.spot(2, near=(sx, sy), rmin=10, rmax=40)
        before = {t for k in run.known.values() for t in k}
        self.detect_stream([(src, "apriltag_fire", "fire", ax_, ay_, 102,
                             dict(det="false_alarm", shown="fire? (reflection)"))], 6.0)   # 火要連續 5 s（2026-11-25）
        fa = self.wait_event(lambda d: d.get("event_type") == "fire" and self.event_near(d, ax_, ay_) and
                             d.get("state") == "DISPATCHED", 15)
        rejected_ok, rej_detail = False, "event_manager 沒有派遣"
        if fa:
            rej_inc = fa["event_id"]
            _, w0 = self.wait_echo(self.approval_file, lambda f, _: f.get("incident_id") == rej_inc and
                                   f.get("state") == "1", 10)
            run.sleep(1.0)
            self.note("operator: false alarm (reflection) -> reject")
            ok_r, _ = self.approve_incident(rej_inc, False, "false alarm")
            self.det_status("false_alarm", "rejected", "operator: false alarm (reflection) - rejected, no task")
            _, rdoc = self.wait_echo(self.approval_file, lambda f, _: f.get("incident_id") == rej_inc and
                                     f.get("state") == "4", 5)
            fa_state = self.wait_event_state(rej_inc, ("FALSE_ALARM",), 5)
            run.sleep(2.0)
            leak = {t for k in run.known.values() for t in k} - before
            rejected_ok = ok_r and w0 is not None and rdoc is not None and fa_state is not None and not leak
            rej_detail = (f"{rej_inc} 等核准{'有' if w0 else '沒有'}、拒絕{'成功' if ok_r else '失敗'}、事件 "
                          f"{(self.event(rej_inc) or {}).get('state')}、{'多出任務（錯）' if leak else '沒建任務'}")
        # G20：外部規劃器（例如之後的 VLM 提案）給了錯誤的 spec → 閘道拒絕，機器人收不到（event_manager 自己的展開先檢查過）
        bad_inc = self.incident_name("badspec")
        fx, fy = self.spot(2, near=(sx, sy), rmin=10, rmax=40, away=[(ax_, ay_)], gap=8)
        before = {t for k in run.known.values() for t in k}
        got = {}
        for code, bad in (("UNKNOWN_ACTION", '{"steps": [{"action": "extinguish_now"}]}'),
                          ("PARAM_OUT_OF_RANGE", '{"steps": [{"action": "inspect", "object": "fire", '
                                                 '"params": {"duration_s": 1000}}]}')):
            self.inject(bad_inc, "ground_fire_verify", 1, 2, 2, GROUND, fx, fy, spec=bad, expect_reject=True)
            got[code] = code in self.last_reject
        run.sleep(2.0)
        leaked = ({t for k in run.known.values() for t in k}) - before
        self.check("G20", "TaskSpec 檢查：外部規劃器的錯誤 spec 被閘道拒絕（錯誤碼），機器人收不到", all(got.values()) and not leaked,
                   "、".join(f"{c} {'拒絕' if v else '沒擋到'}" for c, v in got.items()) +
                   (f"；多出 {len(leaked)} 個任務（錯）" if leaked else "；機器人沒有收到"),
                   "bad TaskSpec rejected (UNKNOWN_ACTION, PARAM_OUT_OF_RANGE); no robot saw it")
        # G15R：一隻狗在建組前離線
        late = dogs[-1]
        self.crash(late)
        # 真的火：偵測串流帶截圖的參照（attrs）→ event_manager 派火警範本、證據一起注入；要核准 → 等待中機器人收不到 → 核准才注入
        ev = f"evidence://{env.name(src)}/fire_101/snapshot.jpg"
        t_d = time.time()
        self.detect_stream([(src, "apriltag_fire", "fire", fx, fy, 101, dict(det="fire", attrs={"snapshot_uri": ev}))], 6.0)
        t_g, det = self.wait_detection(src, "fire", t_d, 10)
        fe = self.wait_event(lambda d: d.get("event_type") == "fire" and self.event_near(d, fx, fy) and
                             d.get("state") == "DISPATCHED", 15) if det else None
        if fe is None:
            self.check("G18", "核准", False, ("沒有派遣" if det else "閘道沒收到偵測") + f"；誤報：{rej_detail}")
            for c in ("G15", "G15R", "G19"):
                self.check(c, "火警事件", False, "event_manager 沒有派火警範本（看 node_events.log）")
            self.revive(late)
            self.set_approval_types([])
            return
        inc = fe["event_id"]
        before = {t for k in run.known.values() for t in k}
        _, wdoc = self.wait_echo(self.approval_file, lambda f, _: f.get("incident_id") == inc and f.get("state") == "1", 10)
        run.sleep(3.0)
        waiting_leak = ({t for k in run.known.values() for t in k}) - before
        self.note("operator approves the fire response")
        ok_a, _ = self.approve_incident(inc, True, "confirmed")
        _, idoc = self.wait_echo(self.approval_file, lambda f, _: f.get("incident_id") == inc and f.get("state") == "3", 5)
        roles = self.wait_event_roles(inc, 10, count=2)
        self.track_roles(inc, roles)
        self.set_approval_types([])
        gv = roles.get("ground_fire_verify")
        hg, tg = self.wait_holder(gv, 25) if gv else (None, None)
        self.check("G18", "核准：要核准的先等（機器人收不到）、核准後才注入；誤報被拒絕的不建任務、事件標誤報",
                   wdoc is not None and not waiting_leak and ok_a and gv and hg is not None and idoc is not None and
                   rejected_ok,
                   f"等待 {'有' if wdoc else '沒有'}、等待中{'多出任務（錯）' if waiting_leak else '沒有任務'}；核准 → "
                   f"{'注入、' + env.name(hg) + ' 接手' if hg else '沒人接'}；誤報：{rej_detail}",
                   f"approved -> injected, {env.name(hg) if hg else '-'} takes it; false alarm rejected")
        # G15：地面角色給狗、無人機出價 0
        run.sleep(1.0)
        bids = self.bids_at(gv, (tg or time.time()) + 0.5) if gv else {}
        uav_bids = {v: b for v, (b, _) in bids.items() if not env.is_dog(v)}
        uav_zero = bool(uav_bids) and all(b == 0 for b in uav_bids.values())
        # G15R：離線的狗回來補到任務定義
        t_r = time.time()
        self.revive(late)
        repaired = run.until(lambda: all(t in run.known.get(late, {}) for t in roles.values()), 15)
        self.check("G15R", "補發：建組時離線的狗回來後補到任務定義", repaired is not None,
                   f"{env.name(late)} 回來 " + (f"{repaired - t_r:.1f} s 後認得 {len(roles)} 個角色" if repaired else "15 s 內沒補到"),
                   f"{env.name(late)} back online: missing task definitions repaired")
        # G19：證據（偵測帶的截圖參照）隨任務、完成回報帶步數、附件、最後位置
        _, edoc = self.wait_echo(self.evidence_file, lambda f, raw: f.get("incident_id") == inc and ev in raw, 5)
        m = self.assigned_msg(hg, gv) if hg else None
        spec_ev = self.spec_field(m.get("spec") if m else "", "evidence")
        spec_ok = isinstance(spec_ev, dict) and spec_ev.get("uri") == ev and "confidence" in spec_ev
        rep_ok, fx2, fy2 = False, 0.0, 0.0
        if hg is not None:
            self.wait_arrived(hg, gv, 60)
            self.progress(hg, gv, 4, 1, ["arrived", "started"])
            run.sleep(1.2)
            fx2, fy2 = self.here(hg)
            atts = [f"evidence://{inc}/snapshot/{env.name(hg)}_{k}.jpg" for k in (1, 2)]
            self.report(hg, gv, True, findings_uri=f"evidence://{inc}/findings/{env.name(hg)}.json", attachments=atts)
            _, rdoc = self.wait_echo(self.report_file, lambda f, _: f.get("task_id") == str(gv), 10)
            self.wait_released(hg, gv, 5.0)
            if rdoc:
                f, raw = rdoc
                pxy = re.search(r"final_position:\s*\n\s+x: (\S+)\s*\n\s+y: (\S+)", raw)
                rep_ok = (f.get("success") == "true" and f.get("completed_steps") == "2" and all(a in raw for a in atts)
                          and pxy is not None and math.dist((float(pxy.group(1)), float(pxy.group(2))), (fx2, fy2)) < 0.5
                          and f.get("missing_findings") == "false" and "- gcs" in raw and "- operator" in raw)
        self.check("G19", "回報與證據：偵測的證據參照隨任務、完成回報帶步數、附件、最後位置", edoc is not None and spec_ok and rep_ok,
                   f"incident_evidence {'有' if edoc else '沒有'}；spec 的 evidence {'uri、信心值' if spec_ok else spec_ev}；"
                   f"回報 {'completed_steps 2、2 個附件、最後位置、channels gcs＋operator' if rep_ok else '不對或沒有'}",
                   f"{env.name(hg) if hg else '-'} reported 2 steps, 2 attachments, final ({fx2:.1f}, {fy2:.1f}); evidence linked")
        for t in roles.values():
            if t != gv:
                self.finish_role(t, started=True)
        done = run.until(lambda: all(self.closed_anywhere(t) for t in roles.values()), 10)
        resolved = self.review_and_resolve(inc, 10)
        self.check("G15", "UAV 偵測到火 → 閘道 → event_manager 火警範本 → 狗接手地面角色（無人機出價 0）→ 火警閉環、事件結案",
                   hg is not None and env.is_dog(hg) and uav_zero and done is not None and resolved is not None,
                   f"ground_fire_verify → {env.name(hg) if hg else '無'}；無人機出價 " +
                   "、".join(f"{env.name(v)} {b:.0f}" for v, b in sorted(uav_bids.items())) +
                   f"；{'全部完成' if done else '沒有全部完成'}；事件 {inc} {(self.event(inc) or {}).get('state')}",
                   "fire loop closed: a dog verified the fire; UAVs bid 0; incident RESOLVED",
                   latency=round(tg - t_d, 2) if tg else None)

    @staticmethod
    def event_near(d, x, y, r=3.0):
        p = d.get("position") or {}
        return math.dist((float(p.get("x", 1e9)), float(p.get("y", 1e9))), (x, y)) <= r

    # =========================================================================
    # 場景二：資源不足＋失聯＋降級恢復（G12、G5、G7、G9、G10、G11），一次連續的模擬
    # =========================================================================
    def scene2(self, dogs, uavs, GROUND, AIR):
        env, run = self.env, self.run
        self.scene_start("S2", "Scene 2  Resource shortage, lost agents, degraded recovery",
                         "UAVs grounded -> optional overwatch skipped; intrusion with one dog left -> incident escalated, "
                         "one-dog verify; that dog goes offline -> takeover (progress resets); last capable dog lost -> "
                         "fallback; operator cancel -> cascade")
        # ---------- 無人機停飛：optional 空中角色略過（G12） ----------
        for u in uavs:
            self.set_mode(u, 1)
        self.note("all UAVs grounded (MANUAL)")
        run.sleep(2.0)
        inc = self.incident_name("optional")
        p_g = self.spot(2)
        g = self.inject(inc, "ground", 0, 2, 2, GROUND, *p_g)
        o = self.inject(inc, "overwatch_opt", 1, 2, 1, AIR, *self.spot(1, near=p_g, rmin=3, rmax=10), optional=True)
        hg, _ = self.wait_holder(g, 15)
        t_skip = run.until(lambda: self.closed_anywhere(o), 30.0)
        logged = self.gcs_log_has(f"optional 角色 {self.task_name(o)} 略過")
        g_alive = hg is not None and not self.closed_anywhere(g)
        self.check("G12", "optional 略過：沒有能做的無人機 → 空中角色略過，地面角色照做", bool(t_skip and logged and g_alive),
                   f"空中角色 {'略過' if t_skip else '30 s 內沒有關閉'}（閘道 log {'有' if logged else '沒有'}）；"
                   f"地面角色 {'照做（' + env.name(hg) + '）' if g_alive else '沒有照做'}",
                   "no UAV available: optional overwatch SKIPPED, ground role continues")
        if g_alive:
            self.finish_role(g)

        # ---------- 入侵事件、只剩 1 隻狗能用 → 整組湊不齊、取消＋fallback（G5）→ event_manager 降級派單狗確認（G7） ----------
        # 入侵範本要 front、rear 兩隻不同的狗（all-or-nothing）；其他狗被人工接管、無人機停飛 → 湊不齊 → 閘道 10 s 後整組取消、
        # FallbackRequest（single_dog_verify）→ event_manager 升級原事件、派降級的子事件（L5＋L6 C 批：原本是假 Planner）
        d0 = dogs[0]
        for d in dogs[1:]:
            self.set_mode(d, 1)
        self.note("operators take over " + ", ".join(env.name(d) for d in dogs[1:]) + ": only " + env.name(d0) + " left")
        run.sleep(2.0)
        since = time.time()
        ix, iy = self.spot_in_zone("Z_HV_A")
        self.detect_stream([(d0, "person_yolo_v1", "person", ix, iy, 55, dict(det="intruder2", shown="intruder"))], 3.0)
        ev2 = self.wait_event(lambda d: d.get("event_type") == "perimeter_intrusion" and self.event_near(d, ix, iy) and
                              not d.get("parent") and d.get("rule") == "perimeter_intrusion", 15)
        inc = ev2["event_id"] if ev2 else None
        tids = list(self.wait_event_roles(inc, 10, count=4).values()) if inc else []
        if inc:
            self.track_roles(inc, self.event_roles(inc))
        self.timer("since group injected", "group recovery 10 s")
        run.sleep(6.0)
        assigned_early = [t for t in tids if run.ever_held(t, since)]
        fb = inc is not None and self.wait_file(self.fallback_file, [f"incident_id: {inc}",
                                                                     "fallback_template: single_dog_verify"], 15)
        closed = run.until(lambda: all(self.closed_anywhere(t) for t in tids), 5) if tids else None
        self.check("G5", "all-or-nothing 湊不齊：不發任務，10 s 後整組取消、FallbackRequest",
                   inc is not None and not assigned_early and fb and closed is not None,
                   (f"事件 {inc}：4 個角色、能用的狗 1 隻；發過 current_task 的 {len(assigned_early)} 個；"
                    f"fallback_request {'有' if fb else '沒有'}；整組 {'已' if closed else '沒有'}取消") if inc else
                   "event_manager 沒有派入侵範本", "team needs 2 distinct dogs, only 1 left: nothing assigned; group cancelled")
        if tids and not closed:
            self.cancel(tids)
        child = f"{inc}-fb1" if inc else None
        h, verify, t_f = None, None, time.time()
        if fb:
            ce = self.wait_event(lambda d: d.get("event_id") == child and d.get("rule") == "single_dog_verify", 10)
            if ce:
                verify = self.wait_event_roles(child, 10, count=1).get("verify")
                self.track_roles(child, {"verify": verify})
                h, t = self.wait_holder(verify, 15) if verify else (None, None)
        parent_state = (self.event(inc) or {}).get("state") if inc else None
        self.check("G7", "event_manager：收到 fallback_request → 原事件升級、派降級子事件 single_dog_verify、有狗接",
                   h is not None and parent_state == "ESCALATED",
                   (f"{inc} {parent_state}；子事件 {child}（single_dog_verify）→ {env.name(h)} {t - t_f:.1f} s 拿到"
                    if h is not None else "沒有 fallback_request" if not fb else f"子事件 {child} 15 s 內沒人接"),
                   f"event_manager: {inc} ESCALATED -> {child} single_dog_verify -> {env.name(h) if h else '-'}")
        for d in dogs[1:]:
            self.set_mode(d, 0)
        self.note("all dogs back in service")

        # ---------- 單狗確認的那隻到場、開始執行後斷線 → 等 P0 接手時限後別隻接手（G9）；事件的進度依有效版本退回（EP2） ----------
        if h is None:
            self.check("G9", "失聯接手", False, "沒有 fallback 任務可以測")
            self.check("EP2", "換人後舊進度不算", False, "沒有 fallback 任務可以測")
        else:
            self.wait_arrived(h, verify, 60)
            self.progress(h, verify, 4, 1, ["arrived", "started"])
            executing = self.wait_event_state(child, ("EXECUTING",), 5)
            t_k = self.crash(h)
            self.timer("since offline", "takeover P0 10 s")
            h2, t2 = self.wait_holder(verify, 30, exclude=(h,))
            run.until(lambda: False, max(0.0, t_k + 25 - time.time()))
            fb9 = self.fallback_for(child)
            self.check("G9", "失聯接手成功：等 P0 接手時限後別隻接手，組不取消、沒有 fallback",
                       h2 is not None and t2 - t_k >= 10.0 and not fb9 and not self.closed_anywhere(verify),
                       f"{env.name(h)} 斷線 → " + (f"{env.name(h2)} {t2 - t_k:.1f} s 後接手（要 ≥ 10 s）" if h2 else
                                                    "30 s 內沒人接手") + f"；fallback {'有（錯）' if fb9 else '沒有'}",
                       f"{env.name(h2) if h2 else '-'} took over {t2 - t_k:.1f} s after {env.name(h)} went offline"
                       if h2 else "nobody took over", latency=round(t2 - t_k, 2) if h2 else None)
            if h2 is not None:
                self.finish_role(verify, started=True)
            resolved = self.review_and_resolve(child, 10)
            states = self.event_states(child)
            names = [x for x, _ in states]
            fell = any(x == "DISPATCHED" and "舊進度不算" in why for x, why in states)
            self.check("EP2", "換人後舊進度不算：EXECUTING → 接手（新的指派版本）退回 DISPATCHED → 新的執行者 EXECUTING → "
                       "RESOLVED，原事件跟著結案",
                       executing is not None and fell and self.in_order(names, ["EXECUTING", "DISPATCHED", "EXECUTING",
                                                                                "RESOLVED"]) and resolved is not None and
                       (self.event(inc) or {}).get("state") == "RESOLVED",
                       f"{child}：" + " → ".join(names) + f"；原事件 {inc} {(self.event(inc) or {}).get('state')}",
                       "takeover: old executor's progress dropped (back to DISPATCHED), new executor -> RESOLVED")
            self.revive(h)

        # ---------- 無人機恢復；兩隻狗被人工接管，剩下那隻也斷線 → 接手逾時才 fallback（G10） ----------
        for u in uavs:
            self.set_mode(u, 0)
        self.note("UAVs back in service")
        d0 = dogs[0]
        others = [d for d in dogs if d != d0]
        for d in others:
            self.set_mode(d, 1)
        self.note("operators take over " + ", ".join(env.name(d) for d in others) + ": only " + env.name(d0) + " left")
        run.sleep(2.0)
        inc = self.incident_name("timeout")
        p_g = self.spot(2, near=self.here(d0), rmin=15, rmax=45)
        g = self.inject(inc, "ground", 0, 2, 2, GROUND, *p_g, fallback="fb_timeout")
        a = self.inject(inc, "overwatch", 1, 2, 1, AIR, *self.spot(1, near=p_g, rmin=3, rmax=10), precedence=1,
                        fallback="fb_timeout")
        hg, _ = self.wait_holder(g, 15)
        ha, _ = self.wait_holder(a, 15)
        if hg is None or ha is None:
            self.check("G10", "接手逾時才 fallback", False, f"指派（地面 {hg}、空中 {ha}）")
        else:
            self.wait_arrived(hg, g, 60)
            t_k = self.crash(hg)
            self.timer("since offline", "takeover ~11.5 s, fallback ~21.5 s")
            run.until(lambda: self.fallback_for(inc) or self.closed_anywhere(g), 19.0)
            early = self.fallback_for(inc) or self.closed_anywhere(g)
            t_fb = run.until(lambda: self.fallback_for(inc), max(1.0, t_k + 32 - time.time()))
            both = run.until(lambda: self.closed_anywhere(g) and self.closed_anywhere(a), 5.0)
            self.check("G10", "接手逾時才 fallback：撤銷後 10 s 沒人接 → 取消失效＋依賴的角色、fallback",
                       not early and t_fb is not None and 20.0 <= t_fb - t_k <= 30.0 and both is not None,
                       f"斷線後 19 s 內{'有（錯）' if early else '沒有'}取消；fallback " +
                       (f"{t_fb - t_k:.1f} s（要 20～30 s）" if t_fb else "沒有") + f"；兩個角色{'都' if both else '沒有都'}取消",
                       f"RECOVERY_TIMEOUT {t_fb - t_k:.1f} s after offline -> both roles cancelled, fallback"
                       if t_fb else "no fallback", latency=round(t_fb - t_k, 2) if t_fb else None)
            self.revive(hg)
        for d in others:
            self.set_mode(d, 0)
        self.note("all dogs back in service")
        run.sleep(2.0)

        # ---------- 值班取消一個角色 → 連鎖撤銷（G11） ----------
        inc = self.incident_name("cascade")
        p_a = self.spot(2)
        a = self.inject(inc, "A_ground", 0, 3, 2, GROUND, *p_a, fallback="fb_cascade")
        b = self.inject(inc, "B_after_A", 1, 3, 1, AIR, *self.spot(1, near=p_a, rmin=3, rmax=12), precedence=1,
                        fallback="fb_cascade")
        c = self.inject(inc, "C_indep", 2, 3, 2, GROUND, *self.spot(2, away=[p_a]), fallback="fb_cascade")
        held = all(self.wait_holder(t, 15)[0] is not None for t in (a, b, c))
        run.sleep(2.0)
        self.note("operator cancels role A")
        self.cancel([a])
        b_closed = run.until(lambda: self.closed_anywhere(b), 6.0)
        fb = self.wait_file(self.fallback_file, [f"incident_id: {inc}"], 6.0)
        run.sleep(2.0)
        c_alive = bool(run.holders(c)) and not self.closed_anywhere(c)
        self.check("G11", "連鎖撤銷：取消 A → 依賴 A 的 B 取消、不依賴的 C 照做、fallback", held and b_closed and fb and c_alive,
                   f"指派 {'齊' if held else '不齊'}；B {'已' if b_closed else '沒有'}取消；"
                   f"C {'照做' if c_alive else '被取消或沒人拿'}；fallback {'有' if fb else '沒有'}",
                   "A cancelled -> B (depends on A) cancelled, C continues, fallback sent")
        if c_alive:
            self.finish_role(c)

    # =========================================================================
    # 場景三：禁區＋協同排程＋優先級搶占（G16、G17、G13、G21A、G21B），一次連續的模擬
    # =========================================================================
    def scene3(self, dogs, uavs, GROUND, AIR):
        env, run = self.env, self.run
        self.scene_start("S3", "Scene 3  Zone policy, coordinated scheduling, priority preemption",
                         "observation point in a no-dog zone -> UAV; patrolling dog takes a coordinated task; only capable "
                         "dog preempted by P0; same-level preempt margin; P0 with no free dog -> watchdog")
        # ---------- 禁區（G16） ----------
        fx, fy = self.spot_in_zone("Z_NODOG_TB34")   # 2026-12-08 起禁狗區只有 TB3、TB4（＋起降區）
        zid = forbidden_zone(self.zones, fx, fy, 2)
        free = self.inject(self.incident_name("zone_free"), "observer", 0, 1, 0, ["rgb_camera"], fx, fy, forbidden=True)
        h, t_h = self.wait_holder(free, 20)
        run.sleep(1.0)
        bids = self.bids_at(free, (t_h or time.time()) + 0.5)
        dog_why = {v: w for v, (b, w) in bids.items() if env.is_dog(v)}
        dogs_blocked = bool(dog_why) and all(w == "zone_forbidden" for w in dog_why.values())
        rejected = self.inject(self.incident_name("zone_dog"), "front", 0, 1, 2, GROUND, *self.spot_in_zone("Z_NODOG_TB34"),
                               forbidden=True, expect_reject=True) is None
        reason_ok = rejected and "ZONE_FORBIDDEN" in self.last_reject
        self.check("G16", "區域：狗禁入區的觀察點 → 狗不出價、無人機接；限狗的任務閘道直接拒絕",
                   zid is not None and h is not None and not env.is_dog(h) and dogs_blocked and reason_ok,
                   f"禁區 {zid}；自由競標 → {env.name(h) if h else '沒人'}、狗的原因 " +
                   ("、".join(f"{env.name(v)} {w}" for v, w in sorted(dog_why.items())) or "（沒讀到）") +
                   f"；限狗 → {'拒絕：' + self.last_reject[:80] if rejected else '被接受（錯）'}",
                   f"{zid}: dogs ZONE_FORBIDDEN, {env.name(h) if h else '-'} takes it; dog-only task rejected")
        if h is not None:
            self.finish_role(free)

        # ---------- 協同排程（G17）：巡檢中的狗接下要等 UAV 觀測的地面角色 ----------
        a_dog, b_dog = dogs[0], dogs[1]
        rest = dogs[2:]
        for v in rest:
            self.set_mode(v, 1)
        if rest:
            self.note(", ".join(env.name(v) for v in rest) + " under maintenance (MANUAL)")
        ax, ay = self.here(a_dog)
        bx, by = self.here(b_dog)
        P2 = 2
        pp = self.spot(2, near=(ax, ay), rmin=3, rmax=6)
        patrol = self.inject(self.incident_name("patrol"), "patrol", 0, 1, 2, GROUND, *pp, priority=P2, service_time=15.0)
        hp, _ = self.wait_holder(patrol, 10)
        # 協同任務點：A 的巡檢點比空閒的 B 近 6 m 以上、15～35 m（A 巡檢做完再走過去，仍比 UAV 觀測完 30 s 早）
        rx, ry = self.spot(2, check=lambda x, y: 15 <= math.dist(pp, (x, y)) <= 35 and
                           math.dist((bx, by), (x, y)) - math.dist(pp, (x, y)) >= 6)
        inc = self.incident_name("coop")
        air_spec = json.dumps({"steps": [{"action": "go_to"}, {"action": "inspect", "object": "person",
                                                               "params": {"duration_s": 30}}]}, separators=(",", ":"))
        gnd_spec = json.dumps({"steps": [{"action": "go_to"},
                                         {"action": "inspect", "object": "person", "params": {"duration_s": 3},
                                          "wait_for": [{"role_index": 0, "milestone": "has_observation"}]}]},
                              separators=(",", ":"))
        air = self.inject(inc, "aerial_overwatch", 0, 2, 1, AIR,
                          *self.spot(1, near=(rx, ry), rmin=1, rmax=3, obstacles=False), spec=air_spec, priority=P2,
                          service_time=30.0)
        ha, _ = self.wait_holder(air, 15)
        run.sleep(1.5)                  # 狗收到 UAV 的位置（AGENT_STATE）與空中角色的得標者
        gnd = self.inject(inc, "ground_verify", 1, 2, 2, GROUND, rx, ry, spec=gnd_spec, precedence=0b01, priority=P2,
                          service_time=10.0)
        run.sleep(4.0)
        queued = gnd in run.paths.get(a_dog, []) and run.assigned.get(a_dog, (None,))[0] == patrol
        early = [env.name(u) for u in run.holders(gnd)]
        bids = self.bids_at(gnd, time.time())
        t_pd = None
        if hp == a_dog:
            self.wait_arrived(a_dog, patrol, 20)
            self.report(a_dog, patrol, True)
            t_pd = time.time()
            self.wait_released(a_dog, patrol, 5.0)
        hg, _ = self.wait_holder(gnd, 10)
        waiting = hg is not None and self.wait_gate(hg, 1, 1, 5) is not None
        t_obs = None
        if ha is not None:
            self.wait_arrived(ha, air, 40)
            self.progress(ha, air, 4, 1, ["target_localized"])
            run.sleep(4.0)
            self.progress(ha, air, 4, 1, ["target_localized", "has_observation"])
            t_obs = time.time()
        opened = hg is not None and self.wait_gate(hg, 1, 0, 10) is not None
        for t in (gnd, air):
            self.finish_role(t)
        for v in rest:
            self.set_mode(v, 0)
        # 對照組（2026-12-13，--node-param coop_bidding=false）：不算「等 UAV 觀測」的有效到達，空閒的 B 自己到得早、出價較高
        # → 地面角色給 B（到了乾等觀測）；預期反過來。和預設那輪比，就是協同出價的效果
        coop_off = ("coop_bidding", "false") in [(k, v.lower()) for k, v in getattr(env, "node_params", [])]
        if coop_off:
            self.check("G17", "協同出價對照（coop_bidding=false）：地面角色改由空閒的狗接（自己到得早、到了乾等觀測）",
                       hp == a_dog and ha is not None and hg == b_dog and waiting and opened,
                       f"巡檢 → {env.name(hp) if hp else '沒人'}、空中 → {env.name(ha) if ha else '沒人'}；地面角色 → "
                       f"{env.name(hg) if hg else '沒人'}（預期空閒的 {env.name(b_dog)}）；出價 " +
                       "、".join(f"{env.name(v)} {b:.1f}（{w}）" for v, (b, w) in sorted(bids.items()) if env.is_dog(v)) +
                       f"；gate {'先等後 OPEN' if waiting and opened else '不對'}",
                       f"without coop bidding the idle {env.name(b_dog)} takes the role and waits for the observation",
                       latency=round(t_obs - t_pd, 2) if t_pd and t_obs else None)
        else:
            self.check("G17", "協同出價：要等 UAV 觀測的地面角色由正在巡檢的狗接，巡檢做完再前往；觀測完 gate 才 OPEN",
                     hp == a_dog and ha is not None and not env.is_dog(ha) and queued and not early and hg == a_dog and
                     t_pd is not None and t_obs is not None and t_pd < t_obs and waiting and opened,
                     f"巡檢 → {env.name(hp) if hp else '沒人'}、空中 → {env.name(ha) if ha else '沒人'}；地面角色 " +
                     (f"排在 {env.name(a_dog)} 的巡檢後面" if queued else f"沒排在 {env.name(a_dog)} 後面（提早拿到：{'、'.join(early) or '無'}）") +
                     "；出價 " + "、".join(f"{env.name(v)} {b:.1f}（{w}）" for v, (b, w) in sorted(bids.items()) if env.is_dog(v)) +
                     f"；最後由 {env.name(hg) if hg else '沒人'} 做、gate {'先等後 OPEN' if waiting and opened else '不對'}",
                     f"{env.name(a_dog)} patrolled first, then took the coordinated role; gate opened after the observation",
                     latency=round(t_obs - t_pd, 2) if t_pd and t_obs else None)

        # ---------- 優先級搶占（G13）：唯一能做的狗在 P3 巡檢中被 P0 搶占，做完接回 P3 ----------
        sp = self.special_dog()
        if sp is None:
            self.check("G13", "優先級搶占", False, "config 的 group.special_dog 沒設定、或那隻狗沒有啟動")
            self.check("G21A", "搶占遲滯", False, "config 的 group.special_dog 沒設定、或那隻狗沒有啟動")
        else:
            d = sp[0]
            caps = GROUND + [sp[1]]
            dx, dy = self.here(d)
            p3 = self.inject(self.incident_name("patrol"), "patrol_P3", 0, 1, 2, caps,
                             *self.spot(2, near=(dx, dy), rmin=25, rmax=45), priority=3)
            h3, _ = self.wait_holder(p3, 15)
            t_sw = p3_open = h3b = None
            others = []
            if h3 == d:
                run.sleep(4.0)
                hx, hy = self.here(d)
                self.note(f"urgent P0 (needs {sp[1]}): only {env.name(d)} can do it", vehicle=d)
                t0 = time.time()
                p0 = self.inject(self.incident_name("urgent"), "urgent_P0", 0, 1, 2, caps,
                                 *self.spot(2, near=(hx, hy), rmin=8, rmax=30), priority=0)
                t_sw = run.until(lambda: run.assigned.get(d, (None,))[0] == p0, 10.0)
                p3_open = not self.closed_anywhere(p3)
                if t_sw:
                    self.finish_role(p0)
                h3b, _ = self.wait_holder(p3, 40)
                others = sorted({u for (t, u, task, _) in run.history if task in (p0, p3) and u != d})
                if h3b is not None:
                    self.finish_role(p3)
            self.check("G13", "優先級搶占：只有一台能做 → 它中斷 P3 改做 P0，做完再接回 P3",
                       h3 == d and t_sw is not None and p3_open and h3b == d and not others,
                       f"P3 → {env.name(h3) if h3 else '沒人'}；" + (f"{t_sw - t0:.2f} s 換成 P0" if t_sw else "沒換成 P0") +
                       f"；P3 {'沒被關閉' if p3_open else '被關閉或沒測'}、之後由 {env.name(h3b) if h3b else '沒人'} 接回",
                       f"{env.name(d)} interrupted P3 for P0 in {t_sw - t0:.2f} s, then returned to P3"
                       if t_sw else "no preemption", latency=round(t_sw - t0, 3) if t_sw else None)

            # ---------- 搶走 all-or-nothing 組裡的一個角色（G22A、G22B，2026-12-16）----------
            # docs/cbba_scope_single_vs_team.md 第 4 節：搶占原本只驗過單一任務（G13、m3_preempt）。cb4_design.md：角色被搶走是
            # 「暫時不完整」（撤銷、重新競標），閘道等 group_recovery_timeout_s 10 s；期間有人得標就算恢復、整組不取消
            for code, only_d in (("G22A", False), ("G22B", True)):
                self.g22(code, only_d, d, caps, GROUND, dogs)

            # ---------- 搶占遲滯（G21A）：同級 B1 沒超過 margin 不搶，B2 超過才搶 ----------
            MASK = 0b1100
            dx, dy = self.here(d)
            ta = self.inject(self.incident_name("prA"), "task_A", 0, 1, 2, caps,
                             *self.spot(2, near=(dx, dy), rmin=25, rmax=45), priority=P2)
            h_a, _ = self.wait_holder(ta, 15)
            run.sleep(3.0)
            hx, hy = self.here(d)
            p_b1 = self.spot(2, near=(hx, hy), rmin=5, rmax=25)
            b1 = self.inject(self.incident_name("prB1"), "task_B1", 0, 1, 2, caps, *p_b1, priority=P2,
                             can_preempt=MASK, preempt_margin=100)
            run.sleep(4.0)
            b1_queued = run.assigned.get(d, (None,))[0] == ta and b1 in run.paths.get(d, [])
            if b1_queued:
                self.note(f"B1 below the margin: {env.name(d)} keeps A, B1 queued", vehicle=d)
            t0 = time.time()
            b2 = self.inject(self.incident_name("prB2"), "task_B2", 0, 1, 2, caps,
                             *self.spot(2, near=(hx, hy), rmin=5, rmax=25, away=[p_b1]), priority=P2,
                             value=400.0, can_preempt=MASK, preempt_margin=20)
            t_sw = run.until(lambda: run.assigned.get(d, (None,))[0] == b2, 10.0)
            a_open = not self.closed_anywhere(ta)
            unfinished = self.finish_any((b2, ta, b1))
            others = sorted({u for (t, u, task, _) in run.history if task in (ta, b1, b2) and u != d})
            self.check("G21A", "搶占遲滯：同級任務沒超過 margin 不搶（排在後面），超過才搶",
                       h_a == d and b1_queued and t_sw is not None and a_open and not others and not unfinished,
                       f"A → {env.name(h_a) if h_a else '沒人'}；B1（margin 100 %）{'排在 A 後面' if b1_queued else '不對'}；"
                       f"B2（價值 400、margin 20 %）" + (f"{t_sw - t0:.2f} s 搶占 A" if t_sw else "沒搶占") +
                       f"；A {'沒被關閉' if a_open else '被關閉（錯）'}" + (f"；{len(unfinished)} 個沒做完" if unfinished else ""),
                       f"B1 (margin 100%) queued; B2 (value 400, margin 20%) preempted A in {t_sw - t0:.2f} s"
                       if t_sw else "B2 did not preempt", latency=round(t_sw - t0, 3) if t_sw else None)

        # ---------- P0 看門狗（G21B）：狗都被人工接管，P0 沒人接 ----------
        for v in dogs:
            self.set_mode(v, 1)
        self.note("all dogs taken over by operators (MANUAL)")
        run.sleep(2.0)
        t0 = time.time()
        self.timer("since P0 injected", "watchdog 10 s")
        p0 = self.inject(self.incident_name("p0"), "", 0, 0, 2, GROUND, *self.spot(2), priority=0,
                         fallback="single_dog_verify")
        t_f, _ = self.wait_echo(self.fallback_file, lambda f, _: f.get("task_id") == str(p0) and f.get("reason") == "5", 20)
        _, odoc = self.wait_echo(self.orphan_file, lambda f, raw: f"task_id: {p0}" in raw and f.get("reason") == "10", 5)
        held = run.ever_held(p0, t0)
        for v in dogs:
            self.set_mode(v, 0)
        self.note("dogs back to AUTO")
        h, _ = self.wait_holder(p0, 15)
        if h is not None:
            self.finish_role(p0)
        self.check("G21B", "P0 看門狗：連續 10 s 沒人得標 → task_orphaned P0_UNASSIGNED、FallbackRequest；恢復後有人接",
                   t_f is not None and odoc is not None and not held and 8.0 <= t_f - t0 <= 14.0 and h is not None,
                   (f"注入後 {t_f - t0:.1f} s FallbackRequest" if t_f else "20 s 內沒有 FallbackRequest") +
                   f"、task_orphaned {'P0_UNASSIGNED' if odoc else '沒有'}；狗回到 AUTO 後 {env.name(h) if h else '沒人'}接手",
                   f"P0_UNASSIGNED after {t_f - t0:.1f} s: alert + FallbackRequest; {env.name(h) if h else '-'} took it later"
                   if t_f else "no watchdog", latency=round(t_f - t0, 2) if t_f else None)

    # =========================================================================
    # 場景四：事件流水線（2-1 階段 1 的案例 3、5、9；L5＋L6 C 批，2026-11-23）
    # =========================================================================
    def scene4(self, dogs, uavs):
        env, run = self.env, self.run
        self.scene_start("S4", "Scene 4  Event pipeline: confidence, priority, alarm storm",
                         "medium VLM confidence -> one dog verifies; fire (P0) and left object (P2) at once with one dog "
                         "-> fire first; alarm storm in one zone -> merged into one area patrol")
        # ---------- E3（案例 3）：VLM 中信心 → NEEDS_CHECK → 只派 1 隻確認 ----------
        self.set_vlm({"perimeter_intrusion": {"verdict": "uncertain", "confidence": 0.5}})
        ix, iy = self.spot_in_zone("Z_HV_C")
        # 只送 3 筆（1 s）：分數過 theta_on 之後要再撐 1.5 s 才送 VLM，這段時間不能再有偵測（證據再變強會直接升級成完整範本）
        self.detect_stream([(dogs[0], "person_yolo_v1", "person", ix, iy, 66,
                             dict(det="intruder3", shown="intruder? (VLM unsure)"))], 1.0)
        e3 = self.wait_event(lambda d: d.get("event_type") == "perimeter_intrusion" and self.event_near(d, ix, iy) and
                             d.get("rule") == "single_dog_verify", 15)
        self.set_vlm({})
        h3, roles3 = None, {}
        if e3:
            eid = e3["event_id"]
            roles3 = self.wait_event_roles(eid, 10, count=1)
            self.track_roles(eid, roles3)
            h3, _ = self.wait_holder(roles3.get("verify"), 15) if roles3.get("verify") else (None, None)
            vlm_sent = self.file_has(os.path.join(run.out, "fake_vlm.log"), f"fake_vlm {eid} ")
            needs = self.file_has(os.path.join(run.out, "node_events.log"), f"{eid} VERIFYING -> NEEDS_CHECK")
            if h3 is not None:
                self.finish_role(roles3["verify"], started=True)
            resolved = self.review_and_resolve(eid, 10)
            self.check("E3", "2-1 案例 3：VLM 中信心 → NEEDS_CHECK → 只派 1 隻狗確認（不是完整的入侵範本）",
                       vlm_sent and needs and list(roles3) == ["verify"] and h3 is not None and env.is_dog(h3) and
                       resolved is not None,
                       f"{eid}：VLM {'送了' if vlm_sent else '沒送'}、{'NEEDS_CHECK' if needs else '沒有 NEEDS_CHECK'}、"
                       f"角色 {list(roles3)} → {env.name(h3) if h3 else '沒人'}；{(self.event(eid) or {}).get('state')}",
                       f"VLM 0.5 -> NEEDS_CHECK -> single_dog_verify -> {env.name(h3) if h3 else '-'}")
        else:
            self.check("E3", "2-1 案例 3：中信心只派 1 隻", False, "15 s 內沒有 single_dog_verify 的事件（看 node_events.log）")

        # ---------- E5（案例 5）：兩事件同時、依優先級 ----------
        # 只剩 1 隻狗（其他人工接管、無人機停飛）：遺留物（P2，要停留 30 s 才成立）先派、火（P0）約 1 s 後 →
        # 狗先做火（P0 搶占或排在前面），做完再回來做遺留物；遺留物不會被取消
        d0 = dogs[0]
        for v in dogs[1:] + list(uavs):
            self.set_mode(v, 1)
        self.note("only " + env.name(d0) + " in service (other dogs taken over, UAVs grounded)")
        run.sleep(2.0)
        cam = uavs[0]
        bx, by = self.spot(2, near=self.here(d0), rmin=10, rmax=25)
        fx, fy = self.spot(2, near=self.here(d0), rmin=10, rmax=25, away=[(bx, by)], gap=8)
        bag = (cam, "left_object_yolo", "bag", bx, by, 31, dict(det="bag", shown="left bag"))
        self.detect_stream([bag], 30.0)
        self.detect_stream([bag, (cam, "apriltag_fire", "fire", fx, fy, 103, dict(det="fire5"))], 6.0)
        le = self.wait_event(lambda d: d.get("event_type") == "left_object" and self.event_near(d, bx, by) and
                             d.get("rule") == "left_object_check", 15)
        fe = self.wait_event(lambda d: d.get("event_type") == "fire" and self.event_near(d, fx, fy) and
                             d.get("rule") == "fire_response", 15)
        if not (le and fe):
            self.check("E5", "2-1 案例 5：兩事件同時、依優先級", False,
                       f"遺留物事件 {'有' if le else '沒有'}、火警事件 {'有' if fe else '沒有'}（看 node_events.log）")
        else:
            lo = self.wait_event_roles(le["event_id"], 10, count=1).get("observer")
            fr = self.wait_event_roles(fe["event_id"], 10, count=2)
            gv = fr.get("ground_fire_verify")
            self.track_roles(le["event_id"], {"observer": lo})
            self.track_roles(fe["event_id"], fr)
            t_gv = run.until(lambda: run.assigned.get(d0, (None,))[0] == gv, 20)
            lo_open = lo is not None and not self.closed_anywhere(lo)
            if t_gv:
                self.finish_role(gv, started=True)
            t_fdone = time.time()
            h_lo, _ = self.wait_holder(lo, 20) if lo else (None, None)
            if h_lo is not None:
                self.finish_role(lo, started=True)
            t_ldone = run.until(lambda: lo is not None and self.closed_anywhere(lo), 10)
            prio = {t: m.get("priority") for t, m in ((t, self.announced(t) or {}) for t in (gv, lo))}
            others = sorted({u for (t, u, task, _) in run.history if task in (gv, lo) and u != d0})
            self.check("E5", "2-1 案例 5：兩事件同時、只有 1 隻狗 → 先做 P0 的火，遺留物（P2）沒被取消、做完火再做",
                       t_gv is not None and lo_open and h_lo == d0 and t_ldone is not None and t_ldone > t_fdone and
                       prio.get(gv) == 0 and prio.get(lo) == 2 and not others,
                       f"火 P{prio.get(gv)}、遺留物 P{prio.get(lo)}；{env.name(d0)} " +
                       ("先做火" if t_gv else "沒拿到火") + f"、遺留物{'還開著' if lo_open else '被關閉（錯）'}、"
                       f"之後由 {env.name(h_lo) if h_lo else '沒人'} 做完" + (f"；別台拿過（錯）{others}" if others else ""),
                       f"{env.name(d0)}: fire (P0) first, then the left bag (P2)")
        for v in dogs[1:] + list(uavs):
            self.set_mode(v, 0)
        self.note("all agents back in service")
        run.sleep(2.0)

        # ---------- E9（案例 9）：告警風暴 → 合併成區域巡查 ----------
        # 同一區（Z_YARD）先 3 件火警（event_manager 的上限 storm_max_per_zone 3）→ 各自派；再 2 件 → 不再各自派，
        # 合併成 1 個區域巡查（zone_patrol）、通知值班；巡查做完 → 合併的事件一起結案
        pts = []
        while len(pts) < 5:
            pts.append(self.spot(2, away=pts, gap=6))
        cams = [uavs[i % len(uavs)] for i in range(5)]
        first = [(cams[i], "apriltag_fire", "fire", *pts[i], 110 + i, dict(det=f"storm{i}", shown="fire")) for i in range(3)]
        self.detect_stream(first, 6.0)
        firsts = [self.wait_event(lambda d, p=p: d.get("event_type") == "fire" and self.event_near(d, *p) and
                                  d.get("rule") == "fire_response", 10) for p in pts[:3]]
        later = [(cams[i], "apriltag_fire", "fire", *pts[i], 110 + i, dict(det=f"storm{i}", shown="fire")) for i in (3, 4)]
        self.note("alarm storm: two more fires in the same zone")
        self.detect_stream(later, 6.0)
        storm = self.wait_event(lambda d: d.get("rule") == "zone_patrol", 10)
        merged = [self.wait_event(lambda d, p=p: d.get("event_type") == "fire" and self.event_near(d, *p) and
                                  d.get("state") == "MERGED", 10) for p in pts[3:]]
        notice = self.wait_file(self.notices_file, ["合併成區域巡查"], 5)
        sid = storm["event_id"] if storm else None
        patrol = self.wait_event_roles(sid, 10, count=1).get("area_patroller") if sid else None
        if sid:
            self.track_roles(sid, {"area_patroller": patrol})
        for f in firsts:
            if f:
                self.track_roles(f["event_id"], self.event_roles(f["event_id"]))
        # 前 3 件的空中監看是 P0，巡查是 P1：無人機要先做完那些才輪到巡查。測試不做那 3 件，由值班標成演練結束
        # （event_manager 取消它們的角色任務），空出載具後巡查才開始
        self.note("operator closes the first three fires (drill) -> area patrol proceeds")
        for f in firsts:
            if f:
                self.resolve_event(f["event_id"], True, "drill cleanup")
        hp = self.finish_role(patrol, started=True, hold_timeout=30.0) if patrol else None
        merged_done = sid is not None and self.run.until(
            lambda: all(m and (self.event(m["event_id"]) or {}).get("state") == "RESOLVED" for m in merged), 10)
        no_own = all(m and not self.event_roles(m["event_id"]) for m in merged)
        n_zone = sum(1 for d in self.events_now().values() if d.get("rule") == "zone_patrol")
        self.check("E9", "2-1 案例 9：同一區告警超過上限 → 合併成 1 個區域巡查、通知值班；巡查做完，合併的事件一起結案",
                   all(firsts) and storm is not None and n_zone == 1 and all(m and m.get("parent") == sid for m in merged)
                   and no_own and notice and hp is not None and bool(merged_done),
                   f"前 3 件各自派 {sum(1 for f in firsts if f)}／3；巡查 {sid}（{storm.get('zone') if storm else '-'}）"
                   f"→ {env.name(hp) if hp else '沒人'}；合併 {[m['event_id'] if m else None for m in merged]}"
                   f"{'、沒有自己的任務' if no_own else '、有自己的任務（錯）'}；值班通知 {'有' if notice else '沒有'}；"
                   f"合併的事件{'都結案' if merged_done else '沒有結案'}",
                   f"5 fires in one zone: 3 dispatched, 2 merged into area patrol {sid} -> {env.name(hp) if hp else '-'}")
        run.sleep(2.0)

    def announced(self, tid):
        """task_announced 裡這個任務的訊息（priority、platform、position…）"""
        for e in self.run.events:
            if e["kind"] == "announced" and e["msg"].get("task_id") == tid:
                return e["msg"]
        return None

    # ---------- 動畫 ----------
    def save_plan(self):
        """group_plan.json（動畫、補畫影片用）"""
        if self.plan["segments"]:
            self.plan["segments"][-1].setdefault("t1", time.time())
        self.plan["results"] = {r["code"]: r["status"] for r in self.res.rows}
        with open(os.path.join(self.run.out, "group_plan.json"), "w", encoding="utf-8") as f:
            json.dump(self.plan, f, ensure_ascii=False, indent=1)

    def animate(self):
        env, run = self.env, self.run
        self.save_plan()   # run_all 中途結束（G0 失敗）時還沒寫
        frames = os.path.join(run.out, "frames")
        env.exec(env.sim(), f"python3 {env.repo}/docker/itest/animate_group.py {run.cout} --frames {run.cout}/frames",
                 log=f"{run.cout}/animate.log")
        encode_frames(frames, os.path.join(run.out, "group.mp4"))


# -----------------------------------------------------------------------------
# UAV 整串（uav）
# -----------------------------------------------------------------------------
class UavSuite(Suite):
    def dist_xy(self, vid, x, y):
        p = self.run.positions.get(vid)
        return math.hypot(p[0] - x, p[1] - y) if p else float("inf")

    def results_of(self, tid, vid, since, success_only=False):
        f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
        return [e for e in self.run.events if e["kind"] == "result" and e["uav"] == vid and e["t"] >= since
                and e["msg"].get(f_id) == tid and (not success_only or e["msg"].get(f_ok) is True)]

    def do_task(self, x, y, reach_timeout=60.0, duration=None):
        """閘道注入巡檢點（go_to → inspect）→ 等指派 → 等飛到 → 等回報；回傳 (task_id, 持有者, 到達時刻, 回報事件, 說明)"""
        dur = duration or self.cfg["uav"]["task_duration"]
        t0 = time.time()
        tid = self.gcs.air_task("U", x, y, dur)
        if tid is None:
            return None, None, None, None, "閘道沒有接受注入（看 node_gcs.log）"
        h, _ = self.wait_holder(tid, 10.0)
        if h is None:
            return tid, None, None, None, "10 s 內沒有人拿到"
        ta = self.run.until(lambda: self.dist_xy(h, x, y) <= 1.5, reach_timeout)
        if ta is None:
            return tid, h, None, None, f"uav{h} 在 {reach_timeout:.0f} s 內沒飛到（剩 {self.dist_xy(h, x, y):.1f} m）"
        self.run.until(lambda: self.results_of(tid, h, t0), dur + 25.0)
        r = self.results_of(tid, h, t0)
        return tid, h, ta, (r[0] if r else None), ""

    def ground_tasks(self, since):
        """地面處置任務（events.jsonl 的 new_task、type 地面）：2026-11-26 起是 GcsPipeline 從 event_manager 派的
        fire_response 地面角色轉寫的（DemoSuite.pipeline_watch），D2、D3、2D 動畫照舊讀這個"""
        f_type = self.cfg["fields"]["task_type"]
        return [e for e in self.run.events if e["kind"] == "new_task" and e["t"] >= since
                and e["msg"].get(f_type) == self.cfg["fields"]["ground_type"]]

    def fire_seen(self, x, y, since, r=3.0):
        """閘道收到的、無人機在 (x, y) 附近看到的火（adapter 的 Detection）"""
        return [d for d in self.gcs.detections() if d["label"] == "fire" and d["agent_id"] in self.env.ids and
                d["x"] is not None and math.hypot(d["x"] - x, d["y"] - y) <= r and
                (d["received"] is None or d["received"] >= since - 1.0)]

    def launch(self, headless, world=None, stack_env=None, on_world=None, together=False, takeoff_gate=None, grounded=()):
        """每台開 cbba_uav.sh，sim 開 PX4（第 1 台開場景）、相機；等全部起飛。回傳是否全部起飛。
        on_world：場景開好（第 1 台 PX4 起來）之後呼叫一次，例如開始錄影。
        together：場景開好就接著開其他台（間隔 2 s，原本每台固定等 12 s），畫面上三台一起出現。
        takeoff_gate：cbba_uav.sh 的 CBBA_TAKEOFF_GATE（BT 等這個檔案才啟動）；全部 PX4 都在送位置之後才建立，一起起飛。
        grounded：不起飛的機號（2026-12-08，demo 的 uav_absent：缺席＝停在起降板上；要有 takeoff_gate），U1 不算它們"""
        env, run, res, u = self.env, self.run, self.res, self.cfg["uav"]
        ids = env.ids
        world = world or u.get("world")
        # 閘道＋event_manager（cbba_gcs，2026-11-26）：任務一律由閘道注入，火警走 Detection → event_manager
        self.gcs = GcsPipeline(env, run)
        if not self.gcs.start():
            res.add("U0", "閘道、event_manager 上線", "FAIL", "看 node_gcs.log、node_events.log")
            return False
        res.add("U0", "閘道、event_manager 上線", "PASS", "cbba_gcs：閘道 200＋event_manager")
        # 無人機的執行端：task_manager（uav_adapter＋正式 BT，2026-11-26 起）
        # 巡檢高度、出生原點一定要給（場景決定，2026-10-24）；速度沒給時用 uav.speed（uav 這組照舊 5 m/s）
        stack_env = {"CBBA_ALTITUDE": f"{u['altitude']:g}", **({"CBBA_SPEED": f"{u['speed']:g}"} if "speed" in u else {}),
                     **(stack_env or {}), **env.spawn_env(), "EXECUTOR": env.executor}
        # 場域（2026-12-08）：有 site-config/<場景> 時無人機也給（狗、閘道本來就給）——cbba_node 照區域出價（禁飛區裡的
        # 任務不出價）、uav_adapter 讀禁飛區、路上繞開（nofly.hpp）
        # 相機橋接（2026-12-11，gz_camera_bridge.sh 在 uav 容器）：要知道 Gazebo 的世界名稱
        if world:
            stack_env.setdefault("CBBA_WORLD", world)
        if world and os.path.isdir(os.path.join(HERE, "..", "..", "site-config", world)):
            stack_env.setdefault("CBBA_SITE_DIR", f"{env.repo}/site-config/{world}")
            stack_env.setdefault("CBBA_REGISTRY_DIR", env.reg(f"{env.repo}/registry"))
        for vid in ids:
            env.exec(env.uav(vid), u["start"].format(id=vid, ns=env.ns(vid)) + env.cbba_extra(), detach=True, env=stack_env,
                     log=f"{run.cout}/stack_uav{vid}.log")
        run.sleep(8.0)
        for i, vid in enumerate(ids):
            senv = {**env.spawn_env(), **({"HEADLESS": "1"} if headless else {})}
            if i == 0 and world:
                senv["CBBA_WORLD"] = world
                if getattr(env, "gz_state_log", False):   # --gz-state-log（2026-12-13）：重播錄影的試驗
                    senv["GZ_RECORD_DIR"] = f"{run.cout}/gz_log"
                if getattr(env, "uav_visual_scale", None):   # 8F（2026-12-13）：無人機外觀縮小（開 Gazebo 的那一台設）
                    senv["UAV_VISUAL_SCALE"] = f"{env.uav_visual_scale:g}"
            env.exec(env.sim(), u["px4_start"].format(id=vid), detach=True, env=senv,
                     log=f"{run.cout}/px4_{vid}.log")
            if i == 0 and together and world:
                # 等場景開好（有 /world/<名稱>/clock）就接著開其他台
                for _ in range(60):
                    if env.exec(env.sim(), f"gz topic -l 2>/dev/null | grep -q '^/world/{world}/clock'").returncode == 0:
                        break
                    time.sleep(1.0)
                run.sleep(3.0)
            else:
                run.sleep(2.0 if together else (20.0 if i == 0 else 12.0))
            if i == 0 and on_world:
                on_world()
        if takeoff_gate:
            # 全部 PX4 都在送位置（開好、加入場景）才讓 BT 啟動、一起起飛
            ok = run.until(lambda: all(v in run.positions for v in ids), 90)
            print(f"  {'全部 PX4 上線' if ok else '90 s 內沒有全部上線'}，同時起飛")
            for vid in ids:
                if vid not in grounded:
                    env.exec(env.uav(vid), f"touch {takeoff_gate}")
        if u.get("camera_start"):
            env.exec(env.sim(), u["camera_start"], detach=True, log=f"{run.cout}/camera.log")

        alt = u["altitude"]
        flying = [v for v in ids if v not in grounded]
        t = run.until(lambda: all(run.armed.get(v) and run.positions.get(v, (0, 0, 0))[2] >= alt - 0.6 for v in flying), 150)
        up = [v for v in flying if run.armed.get(v) and run.positions.get(v, (0, 0, 0))[2] >= alt - 0.6]
        res.add("U1", "起飛到巡檢高度", "PASS" if t else "FAIL", f"已起飛：{up}" + ("" if t else f"（全部 {flying}）") +
                (f"；停在起降板（缺席）：{sorted(grounded)}" if grounded else ""))
        if not t:
            self.dds_diag(ids)
        if t:
            run.sleep(5.0)    # 起飛後 CBBA 開始參與出價
        return t is not None

    def dds_diag(self, ids):
        """U1 失敗時的機內 DDS 診斷（2026-11-09：demo 時 sim 的 ros_bridge 只收到 uav3 的 PX4 話題，uav1、uav2 的 PX4
        明明在飛）。topic list 會列出 ros_bridge 自己訂閱的話題，分不出有沒有人在發，所以改看：
          ① sim 裡新開的程式看到 /uavN/fmu/out/vehicle_status_v1 有幾個發布者（Publisher count）
          ② sim 裡新開的程式能不能真的收到一筆（echo --once）
          ③ 那台自己的容器能不能收到一筆（PX4 → agent 這段正常嗎）
        ①② 有、ros_bridge 沒有 → 只有 ros_bridge 這個程式沒配對；②沒有、③有 → 那台到 sim 的 DDS 不通；③也沒有 → PX4／agent。
        寫到 dds_diag.txt"""
        env, lines = self.env, []
        got = sorted({e.get("uav") for e in self.run.events if e["kind"] == "pos"})
        lines.append(f"ros_bridge 收到位置的：{['uav%d' % v for v in got if v]}")
        for v in ids:
            topic = f"/uav{v}/fmu/out/vehicle_status_v1"
            info = env.exec(env.sim(), f"timeout 20 ros2 topic info --no-daemon --spin-time 8 {topic} 2>&1 | "
                                       "grep -E 'Publisher count|Subscription count'").stdout.strip().replace("\n", "、")
            echo = "timeout 15 ros2 topic echo --once --qos-reliability best_effort --field timestamp " + topic
            in_sim = env.exec(env.sim(), echo).stdout.strip()
            in_uav = env.exec(env.uav(v), echo).stdout.strip()
            lines.append(f"== uav{v}：sim 看到 {info or '（沒有資料）'}；sim 收到一筆：{'有' if in_sim else '沒有'}；"
                         f"uav{v} 容器自己收到一筆：{'有' if in_uav else '沒有'}")
        path = os.path.join(self.run.out, "dds_diag.txt")
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        print(f"  機內 DDS 診斷寫在 {path}")
        for line in lines:
            print("    " + line)

    def run_all(self):
        env, run, res, u = self.env, self.run, self.res, self.cfg["uav"]
        ids = env.ids
        if not self.launch(u.get("headless")):
            return

        if self.want("U2"):
            tid, h, ta, r, why = self.do_task(10.0, 5.0)
            ok = r is not None and r["msg"].get(self.cfg["fields"]["success"]) is True
            if ok:
                run.until(lambda: run.assigned.get(h, (None,))[0] != tid, 5)
            res.add("U2", "單一任務：指派 → 飛到 → 回報完成", "PASS" if ok else "FAIL",
                    why or (f"uav{h} 完成" if ok else f"uav{h} 到了但沒有回報成功"))

        if self.want("U3") and u.get("fire"):
            # 新流程（2026-11-26）：巡檢點在火上 → adapter 看到火、持續發 Detection → 閘道 → event_manager 派 fire_response
            fx, fy = u["fire"]["x"], u["fire"]["y"]
            t0 = time.time()
            tid, h, ta, r, why = self.do_task(fx, fy, duration=10.0)
            seen = self.fire_seen(fx, fy, t0)
            ev = self.gcs.wait_event(lambda d: d.get("event_type") == "fire" and GcsPipeline.near(d, fx, fy, 4.0) and
                                     d.get("rule") == "fire_response", 20.0)
            if not seen:
                res.add("U3", "火警：看到火 → Detection → event_manager 派 fire_response", "FAIL",
                        why or "閘道沒收到火的偵測（相機有開嗎？看 stack_uav*.log 的「看到火」）")
            elif not ev:
                res.add("U3", "火警：看到火 → Detection → event_manager 派 fire_response", "FAIL",
                        f"閘道收到 {len(seen)} 筆偵測，但 20 s 內沒有 fire_response 事件（看 node_events.log）")
            else:
                d0 = seen[0]
                err = math.hypot(d0["x"] - fx, d0["y"] - fy)
                lat = f"，到達後 {d0['received'] - ta:.2f} s" if ta and d0["received"] else ""
                res.add("U3", "火警：看到火 → Detection → event_manager 派 fire_response", "PASS",
                        f"uav{d0['agent_id']} 偵測 {len(seen)} 筆{lat}、位置誤差 {err:.2f} m；事件 {ev['event_id']} "
                        f"{ev.get('state')}，角色 {list(ev.get('roles') or [])}")
            if ev:   # 這組沒有狗：派出的角色（空中監看是 P0，會搶占後面的 P1 任務）取消掉，不干擾 U4～U6
                for t in ev.get("task_ids") or []:
                    if int(t):
                        self.gcs.cancel(int(t))

        if self.want("U4") and u.get("decoy"):
            dx, dy = u["decoy"]["x"], u["decoy"]["y"]
            t0 = time.time()
            tid, h, ta, r, why = self.do_task(dx, dy)
            run.sleep(3.0)
            seen = self.fire_seen(dx, dy, t0, r=6.0)
            ev = [d for d in self.gcs.events_now().values() if d.get("event_type") == "fire" and GcsPipeline.near(d, dx, dy, 6.0)]
            ok = ta is not None and not seen and not ev
            res.add("U4", "誘餌：看得到但不觸發火警", "PASS" if ok else "FAIL",
                    why or ("沒有火的偵測、沒有火警事件" if ok else f"偵測 {len(seen)} 筆、事件 {len(ev)} 個"))

        if self.want("U5"):
            pts = [(20.0, 10.0), (-15.0, 12.0), (5.0, -18.0)][:len(ids)]
            t0 = time.time()
            tids = [self.gcs.air_task(f"U5_{k}", x, y, u["task_duration"]) for k, (x, y) in enumerate(pts)]
            min_d = [float("inf")]

            def all_done():
                for a in ids:
                    for b in ids:
                        if a < b and a in run.positions and b in run.positions:
                            pa, pb = run.positions[a], run.positions[b]
                            min_d[0] = min(min_d[0], math.dist(pa[:3], pb[:3]))
                f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
                return all(any(e["kind"] == "result" and e["msg"].get(f_id) == t and e["msg"].get(f_ok) is True
                               and e["t"] >= t0 for e in run.events) for t in tids)
            done = run.until(all_done, 120.0, step=0.2)
            who = [run.ever_held(t, t0) for t in tids]
            distinct = len({w[0] for w in who if w}) == len(tids)
            ok = done is not None and min_d[0] >= 1.5
            res.add("U5", "多台分配與避碰", "PASS" if ok else "FAIL",
                    f"{'全部完成' if done else '120 s 內沒全部完成'}；持有者 {who}" +
                    ("" if distinct else "（沒有分給不同台）") + f"；機間最近 {min_d[0]:.2f} m", min_distance=min_d[0])

        if self.want("U6"):
            t0 = time.time()
            tid = self.gcs.air_task("U6", 18.0, -20.0, u["task_duration"])
            h, _ = self.wait_holder(tid, 10.0)
            if h is None:
                res.add("U6", "飛行中 PX4 斷線 → 別台接手完成", "FAIL", "沒有人拿到任務")
            else:
                run.sleep(2.0)
                t1 = time.time()
                env.pkill(env.sim(), u["px4_stop_pattern"].format(id=h))
                h2, t2 = self.wait_holder(tid, 15.0, exclude=(h,))
                ok = False
                if h2:
                    run.until(lambda: self.results_of(tid, h2, t1, True), 90.0)
                    ok = bool(self.results_of(tid, h2, t1, True))
                res.add("U6", "飛行中 PX4 斷線 → 別台接手完成", "PASS" if ok else "FAIL",
                        (f"uav{h} 斷線 → uav{h2}，{t2 - t1:.1f} s" + ("，完成" if ok else "，但沒完成")) if h2 else
                        f"uav{h} 斷線後 15 s 沒人接")


# -----------------------------------------------------------------------------
# 展示（demo）：Gazebo 畫面（錄影）＋俯視動畫（MP4）
# -----------------------------------------------------------------------------
class DemoSuite(UavSuite):
    """demo_site（展示用的小場景）開 Gazebo 畫面（地面網格、沒有陰影，docker/gz/gui/cbba_gui.config）。
    流程（fire_mode point，週計畫，2026-10-13）：
      1. 三台一起載入、一起起飛；都到巡檢高度後才同時啟動 cbba_node 和假狗（CBBA_TAKEOFF_GATE、CBBA_START_GATE）
      2. 依 --seed 挑一個 R 點起火（紅色方塊＋tag 101），和 G1～G3 一起建立巡檢任務，CBBA 分給三台
      3. 飛到 R 點的那台懸停時看到 tag 101 → 發布地面處置任務（GROUND_INTERVENTION）→ 假狗得標、走過去、處理、回報
      4. 那台懸停監控到地面任務結束（task_closed）才完成 R 點；全部做完後各自飛回起飛點上空
    fire_mode route（2026-10-12）：出發後在某台的航線上起火，看飛行途中發現、發布地面任務、繼續飛。
    fire_mode side（2026-10-14）：一開始就在 side_points（CSV 的點，例如 G3 航線旁的 R1）起火，不建成任務；
      飛過的那台看到 → 發布地面任務 → 轉向火點上空懸停監控 → 假狗處理完 → 回航線、完成原本的巡檢點（D4 檢查這個順序）。
    Gazebo 畫面：場景裡的俯瞰攝影機（overview_camera）由伺服器錄成 gazebo.mp4；全部完成後停 hold 秒，
    再把 events.jsonl＋demo_plan.json 畫成俯視動畫（animate_demo.py，sim 容器畫每一格、主機的 ffmpeg 合成 demo.mp4）"""

    def __init__(self, env, run, only, hold, seed, speed, record, fire_mode=None, scenario=None,
                 interactive=False, area=None, with_patrol=True):
        super().__init__(env, run, only)
        self.hold, self.seed, self.speed, self.record = hold, seed, speed, record
        self.fire_mode = fire_mode
        self.scenario = scenario      # --scenario 的內容（dict）；有的話 fire_mode = custom
        self.interactive = interactive    # --interactive：terminal 手動插入（也是 custom）
        self.with_patrol = with_patrol    # --interactive 時先建立 demo.patrol（G1～G3）；--no-patrol 不建
        d = self.cfg["demo"]
        self.area = area or d.get("area", [-22.0, 24.0, -14.0, 11.0])   # 手動、隨機插入的範圍 [x0, x1, y0, y1]
        self.min_gap = d.get("min_gap", 3.0)
        # 下視相機看得到的半徑（2026-10-24 從固定 6.5 m 改成看高度）：水平視角 1.74 rad → 半寬 ≈ 1.19 × 高度；
        # 5 m 高時 6.5 m（照舊），yard 8 m 高時 9.6 m。用在「火只讓被指派的那台看到」
        self.view_keep = max(6.5, 1.2 * self.cfg["uav"]["altitude"])
        # 火和任務點（G、M、T）之間至少這麼遠（2026-11-05 使用者：任務點暫時不要和火重疊）：任務點離火 6 m（AirRecon 的
        # view_radius）內時，做那個任務的無人機會移到火點上空監控，和先發現、正在監控的那台搶同一點 → 避碰來回繞圈。
        # 預設 = 下視相機看得到的半徑 view_keep；demo.fire_task_gap 可以改
        self.fire_gap = d.get("fire_task_gap", self.view_keep)
        self.rng = random.Random(seed)
        # 設備（2026-11-05，config 的 demo.equipment）：隨機的任務點、火點照 demo.placement 的比例落在設備旁、設備頂上
        # （只有火）或空地；沒設定的場景照舊用 demo.keep_out 排除障礙物
        self.equip, self.covers = [], []
        eq = d.get("equipment")
        if eq:
            self.equip, self.covers = load_equipment(os.path.join(self.env.host_repo, eq["file"]),
                                                     eq.get("skip", []), eq.get("cover", []))
        self.routine = []         # 例行巡邏的點（run_all 依 demo.routine_patrol 設定，2026-11-26）
        self.spot_info = {}       # (x, y) → dict(where, equip, z)：挑點時的類別（印出來、記在 demo_plan.json、火的高度）
        # 狗也看得到火（2026-11-05，模擬狗的雲台相機；demo.dog_detect）：itest 照狗的位置判斷，狗的 BT 不用改
        self.dog_seen = {}        # (火名, 狗機號) → 第一次在範圍內的時刻
        self.dog_last = {}        # 狗機號 → (x, y)
        self.dog_ev_pos = 0
        self.dog_patrol_segments = []   # 巡邏中的狗的巡檢線（--dog bt 且場景有 dog_patrol 時；火的涵蓋範圍用）
        self.console_done = not interactive
        self.n_task = self.n_fire = self.n_manual = 0

    def points(self):
        path = os.path.join(self.env.host_repo, "docker", "gz", "worlds", f"{self.cfg['demo']['world']}_points.csv")
        pts = {}
        with open(path, encoding="utf-8") as f:
            rows = [l.strip() for l in f if l.strip() and not l.startswith("#")]
        for line in rows[1:]:
            name, x, y, tag = line.split(",")
            pts[name] = (float(x), float(y), int(tag))
        return pts

    def gz_record(self, start, path=""):
        """場景裡的俯瞰攝影機（overview_camera，CameraVideoRecorder 系統）錄影，Gazebo 伺服器自己錄、不用開視窗。
        2026-10-13 前用視窗的 VideoRecorder 按鈕（/gui/record_video）：gz-sim 8＋MinimalScene 沒有人提供這個服務，一直錄不到"""
        svc = f"/{self.cfg['demo']['world']}/overview/record_video"
        req = ('start: true, format: "mp4", save_filename: "%s"' % path) if start else 'stop: true'
        r = self.env.exec(self.env.sim(), f"gz service -s {svc} --reqtype gz.msgs.VideoRecord "
                          f"--reptype gz.msgs.Boolean --timeout 5000 --req '{req}'")
        return "data: true" in (r.stdout or "")

    # ------------------------------------------------------------------ 自訂情境（--scenario，2026-10-14）
    def scenario_items(self, sc, pts):
        """情境檔的 tasks、fires → 待插入的項目（座標用 point 查 CSV，或直接給 x、y）"""
        items = []
        for kind in ("task", "fire", "manual", "request", "intruder", "dock", "alarm", "restore"):
            # count N（2026-10-24）：同一筆展開成 N 個（名稱後面加 1～N），位置要 random；at_range [a, b]：開始後幾秒在這之間隨機
            entries = []
            for it in sc.get(kind + "s", []):
                if int(it.get("count", 1)) > 1:
                    base = it.get("name") or kind[0].upper()
                    entries += [{**it, "name": f"{base}{k + 1}", "count": 1} for k in range(int(it["count"]))]
                else:
                    entries.append(it)
            for i, it in enumerate(entries):
                if "at_range" in it:
                    it = {**it, "at": round(self.rng.uniform(*it["at_range"]), 1)}
                if kind == "restore":
                    x = y = 0.0                   # 能力恢復（2026-12-12）：沒有位置
                elif kind == "intruder":
                    x, y = it["path"][0][:2]      # 入侵者：沿 path 走（2026-11-28）；點可以是 [x, y, 站幾秒]（2026-12-14）
                elif kind == "alarm" and "asset" in it and "x" not in it:
                    x, y = self.device_xy(it["asset"])   # 感測告警（2026-12-10）：設備清單的位置
                elif it.get("random") or it.get("pair") or it.get("behind") or it.get("near_holder"):
                    x = y = None              # 插入時才在範圍內隨機（2026-10-20，使用者：隨機才測得到 CBBA）；對調時才知道
                elif "point" in it:
                    if it["point"] not in pts:
                        raise SystemExit(f"情境檔：{kind} 的 point {it['point']} 不在 {self.cfg['demo']['world']}_points.csv")
                    x, y, _ = pts[it["point"]]
                else:
                    x, y = float(it["x"]), float(it["y"])
                name = it.get("name") or it.get("point") or f"{kind[0].upper()}{i + 1}"
                # delay_range [a, b]：等待秒數在這之間隨機（種子固定就重現）
                delay = self.rng.uniform(*it["delay_range"]) if "delay_range" in it else float(it.get("delay", 0.0))
                items.append(dict(kind=kind, name=name, x=x, y=y, known_point="point" in it and not it.get("random"),
                                  duration=float(it.get("duration", 5.0)),
                                  at=float(it.get("at", 0.0)), after_arrival=it.get("after_arrival"),
                                  after_done=it.get("after_done"), after_manual=it.get("after_manual"),
                                  delay=round(delay, 1), creator=it.get("creator"), alarm=it.get("alarm"),
                                  target=it.get("target"), fire=it.get("fire"),
                                  pair=it.get("pair"), min_dist=float(it.get("min_dist", 15.0)),
                                  wait=float(it.get("wait", 30.0)), behind=it.get("behind"),
                                  path=it.get("path"), speed=float(it.get("speed", 0.6)), stay=float(it.get("stay", 10.0)),
                                  bystander=bool(it.get("bystander")), platform=it.get("platform", ""),
                                  after_hold=it.get("after_hold"), near_holder=bool(it.get("near_holder")),
                                  expect=it.get("expect"), agent=it.get("agent"), capability=it.get("capability"),
                                  after_fault=it.get("after_fault")))
        names = [it["name"] for it in items if it["kind"] == "task"]
        manuals = [it["name"] for it in items if it["kind"] == "manual"]
        for it in items:
            for k in ("after_arrival", "after_done"):
                if it[k] and it[k] not in names:
                    raise SystemExit(f"情境檔：{it['name']} 的 {k} = {it[k]}，沒有這個任務（任務：{', '.join(names)}）")
            if it["after_manual"] and it["after_manual"] not in manuals:
                raise SystemExit(f"情境檔：{it['name']} 的 after_manual = {it['after_manual']}，沒有這個人工指派")
        return items

    def insert_due(self, items, plan, t0):
        """條件達成的項目插入：at（開始後幾秒）、after_arrival（那個任務的執行者到點、1 m 內）、
        after_done（那個任務回報完成），再等 delay 秒"""
        run = self.run
        f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
        now = time.time()
        by_name = {p["point"]: p for p in plan["patrol"]}
        for it in items:
            if it.get("done"):
                continue
            if "ready_t" not in it:
                ref = it["after_arrival"] or it["after_done"]
                p = by_name.get(ref) if ref else None
                if ref and not p:
                    continue
                if it["after_manual"]:
                    m = next(m for m in items if m["kind"] == "manual" and m["name"] == it["after_manual"])
                    if not m.get("done"):
                        continue
                elif it["kind"] == "manual" and it["target"] == "busy" and (
                        now - t0 < it["at"] or not self.busy_uavs(plan)):
                    continue        # 要等到有一台正在做固定任務（G）
                elif it["after_arrival"]:
                    if not any(v in run.positions and math.hypot(run.positions[v][0] - p["x"],
                                                                 run.positions[v][1] - p["y"]) < 1.0
                               for v in run.holders(p["task_id"])):
                        continue
                elif it["after_done"]:
                    if not any(e["kind"] == "result" and e["msg"].get(f_id) == p["task_id"]
                               and e["msg"].get(f_ok) is True for e in run.events):
                        continue
                elif it.get("after_fault"):
                    # 能力故障之後（2026-12-12，m3_hw_fault）：閘道的 /gcs/capability_faults 報了 {agent, capability} 才觸發
                    if now - t0 < it["at"] or not self.fault_seen(it["after_fault"]):
                        continue
                elif it.get("after_hold"):
                    # 搶占的情境（2026-12-11，m3_preempt）：某個值班需求的執行者（狗）離需求點在 [min_dist, max_dist] 時才觸發
                    if now - t0 < it["at"]:
                        continue
                    h = self.hold_state(it["after_hold"], plan)
                    lo, hi = float(it["after_hold"].get("min_dist", 0.0)), float(it["after_hold"].get("max_dist", 1e9))
                    if h is None or not lo <= h["dist"] <= hi:
                        continue
                    if it.get("near_holder"):
                        # 執行者要是明顯最近的那隻（2026-12-12：20261212_013048_demo 挑到的點離另一隻狗更近，
                        # CBBA 照距離給了那隻——分配沒錯，但測不到搶占）；沒有這種點就下一拍再挑
                        others = [xy for d in self.dog_ids(plan) if d != h["holder"] for xy in [self.dog_now(d)] if xy]
                        # 告警從觸發到真的指派給狗約 5.5 s（事件累積、規劃、注入；20261212_061851），這段時間狗照樣往需求點走：
                        # 照「那時牠會在哪」挑點（往需求點走 lead_s × 速度，不超過需求點）
                        lead = float(it["after_hold"].get("lead_s", 5.5)) * float((self.cfg.get("dog") or {}).get("speed", 1.5))
                        tx, ty = h["target"]
                        k = min(1.0, lead / max(h["dist"], 1e-6))
                        ahead = (h["xy"][0] + k * (tx - h["xy"][0]), h["xy"][1] + k * (ty - h["xy"][1]))
                        spot = self.spot_near_dog(ahead, away_from=h["target"], others=others)
                        if spot is None:
                            continue
                        it["x"], it["y"] = spot
                    it["holder"], it["holder_task"] = h["holder"], h["task_id"]
                elif now - t0 < it["at"]:
                    continue
                it["ready_t"] = now
            if now - it["ready_t"] < it["delay"]:
                continue
            if it["kind"] == "manual":
                (self.manual_pair_now if it.get("pair") else self.manual_now)(it, plan, t0, items)
            elif it["kind"] == "request":
                self.request_now(it, plan, t0, items)
            elif it["kind"] == "intruder":
                self.intruder_now(it, plan, t0)
            elif it["kind"] == "alarm":
                self.alarm_now(it, plan, t0)
            elif it["kind"] == "restore":
                self.restore_now(it, plan, t0)
            elif it["kind"] == "dock":
                self.dock_now(it, plan, t0)
            else:
                self.insert_now(it, plan, t0, items)

    def dock_now(self, it, plan, t0):
        """收隊降落（2026-11-30，使用者：情境一看不到 return_to_dock）：經閘道注入一個無人機任務 [return_to_dock]，
        CBBA 決定哪台做；那台飛回自己的起降板降落（平台 LANDED，仍出價），做完 BT 接回例行巡邏、adapter 自動起飛"""
        now = time.time()
        it["done"] = True
        tid = self.gcs.inject(it["name"], it["x"], it["y"], [{"action": "return_to_dock"}], platform=1, priority=2,
                              service_time=30.0) or 0
        plan.setdefault("docks", []).append(dict(name=it["name"], x=it["x"], y=it["y"], t=now, task_id=tid))
        self.reply(f"  {now - t0:5.1f} s  收隊降落 {it['name']}（return_to_dock）→ 閘道注入" +
                   (f" {tid:X}" if tid else "失敗"))

    def check_docks(self, plan, t0):
        """R1：return_to_dock 由哪台做、有沒有降落（平台 LANDED）、之後有沒有自動起飛接回巡邏（adapter 的 log）"""
        docks = plan.get("docks") or []
        if not docks:
            return
        rows, ok = [], True
        for dq in docks:
            tid = dq.get("task_id")
            who = self.role_holders(tid, t0) if tid else []
            done = bool(tid) and self.role_done(tid)
            landed = up = None
            for w in who:
                if not w.startswith("uav"):
                    continue
                try:
                    text = open(os.path.join(self.run.out, f"stack_{w}.log"), encoding="utf-8", errors="replace").read()
                except OSError:
                    continue
                for m in re.finditer(r"\[(\d{10}\.\d+)\] \[uav\d+_adapter\]: 平台狀態 (LANDED|AIRBORNE)", text):
                    t = float(m.group(1))
                    if t < dq["t"]:
                        continue
                    if m.group(2) == "LANDED" and landed is None:
                        landed = t
                    elif m.group(2) == "AIRBORNE" and landed is not None and up is None:
                        up = t
            ok = ok and done and landed is not None
            rows.append(f"{dq['name']}：{' → '.join(who) or '沒人接'} " +
                        ("做完" if done else "沒做完") +
                        (f"，下達後 {landed - dq['t']:.1f} s 降落（LANDED）" if landed else "，沒有降落") +
                        (f"，{up - landed:.1f} s 後自動起飛、接回巡邏" if up else ""))
        self.res.add("R1", "收隊降落：return_to_dock → 降落 → 自動起飛接回巡邏", "PASS" if ok else "FAIL", "；".join(rows))

    def request_now(self, it, plan, t0, items=()):
        """巡檢需求（2026-11-28）：值班、排程指定一個點去看 → fixed_camera.py 送 operator_request 的偵測 → event_manager 的
        inspection_request 事件 → 規劃器展開 inspection_point → 閘道注入（不再由 itest 直接注入、寫死 steps）"""
        now = time.time()
        if it.get("x") is None:
            xy = self.random_spot(plan, items, min_from_uavs=0.0, kind="task")
            if xy is None:
                return
            it["x"], it["y"] = xy
        it["done"] = True
        z = (self.spot_info.get((it["x"], it["y"])) or {}).get("z", 0.0)
        self.env.exec(self.env.sim(), f"patrol_scenario.sh mark-at {it['x']} {it['y']} {it['name']} T {z:g}",
                      env={"CBBA_SCENARIO": self.cfg["demo"]["world"]})
        plan.setdefault("requests", []).append(dict(name=it["name"], x=it["x"], y=it["y"], t=now, platform=it.get("platform", ""),
                                                    during_fault=bool(it.get("after_fault")),
                                                    where=self.where_text(it["x"], it["y"])))
        self.reply(f"  {now - t0:5.1f} s  巡檢需求 {it['name']} ({it['x']:g}, {it['y']:g}) → event_manager")

    ALARMS = {"gas": "氣體外洩", "gauge": "儀表異常", "thermal": "設備過熱"}
    ALARM_EVENT = {"gas": "gas_leak", "gauge": "gauge_anomaly", "thermal": "thermal_anomaly"}   # event_types.yaml

    def alarm_event(self, a):
        """這筆告警的事件：同一種事件類型、4 m 內最近的（三件事放在同一台設備旁，只看位置會對錯）"""
        evs = [e for e in (getattr(self, "all_events", None) or self.gcs.events_now()).values()
               if e.get("event_type") == self.ALARM_EVENT.get(a["alarm"])]
        return GcsPipeline.nearest_event(evs, a["x"], a["y"], 4.0)

    def device_xy(self, asset):
        """devices.csv 的設備位置（id 寫 machine:TB2 或 TB2）"""
        path = os.path.join(self.env.host_repo, "site-config", self.cfg["demo"]["world"], "devices.csv")
        want = asset if ":" in asset else f"machine:{asset}"
        for line in open(path, encoding="utf-8"):
            cols = line.strip().split(",")
            if cols and cols[0] == want:
                return float(cols[2]), float(cols[3])
        raise SystemExit(f"情境檔：alarm 的 asset {asset} 不在 {path}")

    def alarm_now(self, it, plan, t0):
        """感測告警（2026-12-10，s4：狗各有專長）：alarm = gas（固定式氣體偵測器 → gas_leak）、gauge（SCADA 的儀表異常 →
        gauge_anomaly）、thermal（熱像攝影機的熱點 → thermal_anomaly）。fixed_camera.py 持續送偵測，到事件等值班看或結案為止"""
        now = time.time()
        it["done"] = True
        if it.get("alarm") not in self.ALARMS:
            raise SystemExit(f"情境檔：alarm 要是 {', '.join(self.ALARMS)}：{it.get('alarm')}")
        plan.setdefault("alarms", []).append(dict(name=it["name"], alarm=it["alarm"], x=it["x"], y=it["y"], t=now,
                                                  holder=it.get("holder"), holder_task=it.get("holder_task"),
                                                  after_hold=it.get("after_hold"), expect=it.get("expect")))
        self.env.exec(self.env.sim(), f"patrol_scenario.sh mark-at {it['x']} {it['y']} {it['name']} T 0",
                      env={"CBBA_SCENARIO": self.cfg["demo"]["world"]})
        self.reply(f"  {now - t0:5.1f} s  {self.ALARMS[it['alarm']]} {it['name']} ({it['x']:g}, {it['y']:g}) → event_manager")

    def intruder_now(self, it, plan, t0):
        """入侵者（2026-11-28）：沿 path 走，固定監視器看到 → person 偵測（track_id 固定）→ perimeter_intrusion"""
        now = time.time()
        it["done"] = True
        n = len(plan.setdefault("intruders", []))
        # bystander（2026-12-02，M3 第 4 項）：路人，走在禁區外、不該成立事件；監視器、無人機機上相機照樣看得到，
        # 用來測無人機接手時有沒有跟錯人（E1 不要求它變成事件，T1 檢查無人機沒有跟它）
        # 路線的點可以是 [x, y, 站幾秒]（2026-12-14，照伯宇 8F 的入侵者：出電梯在門口站 50 s 等狗來查）：path 只留 (x, y)
        # （其他檢查照舊），每個點的停留另外放 waits
        plan["intruders"].append(dict(name=it["name"], path=[list(p[:2]) for p in it["path"]], speed=it["speed"],
                                      waits=[float(p[2]) if len(p) > 2 else 0.0 for p in it["path"]],
                                      stay=it["stay"], t=now, track=7001 + n, bystander=bool(it.get("bystander"))))
        # Gazebo 的替身（2026-11-30 使用者：Gazebo 看不到入侵者）：紅色直立方塊，同一條路線、同一個時間（intruder_actor.py）
        self.env.exec(self.env.sim(), f"exec python3 {self.env.repo}/docker/itest/intruder_actor.py --world "
                      f"{self.cfg['demo']['world']} --name {it['name']} --path {shlex.quote(json.dumps(it['path']))} "
                      f"--speed {it['speed']} --stay {it['stay']} --start {now}" +
                      (" --color '0.3 0.45 0.75'" if it.get("bystander") else ""), detach=True,
                      log=f"{self.run.cout}/intruder_{it['name']}.log")
        self.reply(f"  {now - t0:5.1f} s  {'路人' if it.get('bystander') else '入侵者'} {it['name']} 出現，"
                   f"沿 {len(it['path'])} 點的路線走")

    def insert_now(self, it, plan, t0, items=()):
        """插入一個任務或起火點。任務點不是場景裡的點（自訂 x、y）時生成藍色平台（models/task_pad）"""
        env, d = self.env, self.cfg["demo"]
        now = time.time()
        it["done"] = True
        scen = {"CBBA_SCENARIO": d["world"]}
        if it.get("x") is None and it.get("behind"):
            xy = self.behind_spot(it, plan, items)
            if xy is None:
                if now - it.get("ready_t", now) < it.get("wait", 30.0):
                    it["done"] = False          # 等下一輪（還沒有懸停中的人工指派、或沒有閒著的無人機）
                    return
                self.reply(f"  {now - t0:5.1f} s  {it['name']}：等了 {it.get('wait', 30.0):g} s 找不到懸停的無人機後方的位置，"
                           f"改成隨機位置")
            else:
                it["x"], it["y"] = xy
        if it.get("x") is None:
            # 任務點同時起火：不放在別台現在的航線、位置附近（下視相機看得到的範圍 view_keep 內），否則別台路過先看到、
            # 停到火點上空監控，CBBA 又把同一點的任務派給另一台 → 兩台搶同一點、避碰來回晃（2026-11-05 SITL，最近 0.45 m；
            # 使用者：先在模擬避免，BT 之後再處理）
            routes = self.uav_routes(plan, items) if it["kind"] == "task" and it.get("fire") is True else ()
            xy = self.random_spot(plan, items, min_from_uavs=0.0, kind="fire" if it["kind"] == "fire" else "task",
                                  avoid_routes=routes)
            if xy is None and it["kind"] == "fire" and it["name"].startswith("F_"):
                self.reply(f"  {now - t0:5.1f} s  {it['name']}：找不到離任務點 ≥ {self.fire_gap:.1f} m 的位置，這次不起火")
                return
            if xy is None:
                it["done"] = False
                return
            it["x"], it["y"] = xy
        if it["kind"] == "task" and it.get("known_point") and it["name"] in getattr(self, "routine", []) and not it.get("fire"):
            self.reply(f"  {now - t0:5.1f} s  {it['name']} 是例行巡邏的點（三台固定巡邏），不建成 CBBA 任務")
            return
        if it["kind"] == "task" and it.get("fire") is True:
            # 任務點同時起火（2026-10-24，情境檔 tasks 的 "fire": true；同互動的 tf）：接到這個任務的那台到點時看到火
            # 2026-11-05：任務點不要和火重疊（同一點時別台路過先看到、停在上面，兩台搶同一點繞圈）→ 另外一個隨機火，
            # 離所有任務點 ≥ fire_gap；火要靠移動中的無人機、狗看到才會被發現，所以只放在有人會經過的範圍（fire_in_coverage）
            self.n_fire += 1
            self.insert_now(dict(kind="fire", name=f"F_{it['name']}", x=None, y=None), plan, t0, items)
        where = self.where_text(it["x"], it["y"])
        z = (self.spot_info.get((it["x"], it["y"])) or {}).get("z", 0.0)   # 設備頂上：標記、火點生成在頂面
        if it["kind"] == "task":
            # T 的 "fire": true 2026-11-05 起是另一個隨機火點（不在同一點），T 照常放黃色圓盤
            if not it.get("known_point"):
                env.exec(env.sim(), f"patrol_scenario.sh mark-at {it['x']} {it['y']} {it['name']} T {z:g}", env=scen)
            tid = self.gcs.air_task(it["name"], it["x"], it["y"], it["duration"]) or 0   # 閘道注入（2026-11-26）
            self.note_task(tid, it["x"], it["y"])
            plan["patrol"].append(dict(point=it["name"], task_id=tid, x=it["x"], y=it["y"], t=now,
                                       duration=it["duration"], kind="G" if it.get("known_point") else "T",
                                       where=where, z=z))
            self.reply(f"  {now - t0:5.1f} s  插入任務 {it['name']} ({it['x']:g}, {it['y']:g}"
                       + (f"，{where}" if where else "") + f")、停留 {it['duration']:g} s")
        else:
            info = self.spot_info.get((it["x"], it["y"])) or {}
            e = next((q for q in self.equip if q["name"] == info.get("equip")), None) if info.get("where") == "top" else None
            if e:
                # 設備頂上起火（2026-11-05 使用者）：那個設備變紅（外殼大 2 cm）、tag 101 貼在頂面；設備旁、空地照舊是紅色圓盤
                cz = e["top"] - e["h"] / 2
                geo = (f"cyl {e['x']} {e['y']} {cz:.3f} {e['r'] + 0.02:.2f} {e['h'] + 0.02:.2f}" if "r" in e else
                       f"box {e['x']} {e['y']} {cz:.3f} {2 * e['hx'] + 0.04:.2f} {2 * e['hy'] + 0.04:.2f} {e['h'] + 0.02:.2f}")
                env.exec(env.sim(), f"patrol_scenario.sh fire-on {it['name']} {it['x']} {it['y']} {geo}", env=scen)
            else:
                env.exec(env.sim(), f"patrol_scenario.sh fire-at {it['x']} {it['y']} {it['name']} {z:g}", env=scen)
            plan["fires"].append(dict(name=it["name"], x=it["x"], y=it["y"], z=z, custom=True, spawned=now, where=where))
            self.reply(f"  {now - t0:5.1f} s  起火 {it['name']} ({it['x']:g}, {it['y']:g}" +
                       (f"，{where}" if where else "") + ")")

    # ---------- 新流程的火警（2026-11-26，無人機 BT 改走 uav_adapter）----------
    # 火不論誰看到（無人機的 adapter、狗、固定監視器）都只送偵測；event_manager 累積成事件、派 fire_response
    # （ground_fire_verify 給狗、aerial_overwatch 給無人機，optional）。下游（D2、D3、2D 動畫、label_gazebo）照舊讀
    # events.jsonl 的 new_task（地面任務）：pipeline_watch 把 event_manager 派的地面角色轉寫成同樣的事件，uav 欄位是發現者
    GROUND_ROLES = ("ground_fire_verify", "verify")
    AIR_ROLE = "aerial_overwatch"

    def note_task(self, tid, x, y):
        """閘道注入的無人機任務寫一筆 new_task 到 events.jsonl（2026-11-27）：2D 動畫、label_gazebo 照舊從 new_task 找任務
        （原本是 ros_bridge 收到 /uavN/new_task 時記的；改由閘道注入後就沒有了）"""
        if not tid:
            return
        msg = dict(task_id=tid, type=1, position=dict(x=float(x), y=float(y), z=0.0))
        with open(os.path.join(self.run.out, "events.jsonl"), "a", encoding="utf-8") as fh:
            fh.write(json.dumps(dict(kind="new_task", uav="gcs", msg=msg, t=time.time(), source="gateway"),
                                ensure_ascii=False) + "\n")

    def prepare_nav2(self, world):
        """B 模式（2026-11-29）：Nav2 的靜態地圖（gen_nav2_map.py，場景的設備）與禁狗區遮罩（zones_to_keepout.py），
        產生在輸出目錄的 nav2/（每次重新產生：場景、區域改了就跟著改）"""
        out = os.path.join(self.run.out, "nav2")
        os.makedirs(out, exist_ok=True)
        repo = self.env.host_repo
        nm = self.cfg.get("worlds", {}).get(world, {}).get("nav2_map") or {}   # 照伯宇的地圖（解析度、範圍、起降板）
        # 室內場（2026-12-13，8F）：地圖本身就是來源（site-config/<場景>/map.yaml，docker/gz/gen_pgm_world.py 產生，和 Gazebo 的牆一樣）
        site_map = os.path.join(repo, f"site-config/{world}/map.yaml")
        if os.path.exists(site_map):
            shutil.copy(site_map, os.path.join(out, "map.yaml"))
            shutil.copy(os.path.join(repo, f"site-config/{world}/map.pgm"), os.path.join(out, "map.pgm"))
            print(f"  Nav2 地圖：site-config/{world}/map.yaml")
        gen = None if os.path.exists(site_map) else [sys.executable, os.path.join(repo, "docker/scripts/gen_nav2_map.py"),
               "--world", os.path.join(repo, f"docker/gz/worlds/{world}_env.sdf.inc"),
               "--zones", os.path.join(repo, f"site-config/{world}/zones.geojson"), "--out", os.path.join(out, "map")] + \
            (["--resolution", str(nm["resolution"])] if "resolution" in nm else []) + \
            (["--extent", str(nm["extent"][0]), str(nm["extent"][1])] if "extent" in nm else []) + \
            [arg for o in nm.get("obstacles", []) for arg in ("--obstacle", o)]
        for cmd in ([gen] if gen else []) + [
                    # 禁區是 costmap 膨脹層前的一層（2026-11-30）：和地圖同一個格網（--like）；外擴只留 0.1 m（邊線的
                    # 離散誤差），機身的距離交給膨脹層；規劃器的站位離邊線 zone_clearance_m（0.8 m）
                    [sys.executable, os.path.join(repo, "ros2_ws/src/swarm_events/scripts/zones_to_keepout.py"),
                     os.path.join(repo, f"site-config/{world}/zones.geojson"), "--out", os.path.join(out, "keepout"),
                     "--like", os.path.join(out, "map.yaml"), "--margin", "0.1"]]:
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode != 0:
                raise SystemExit(f"Nav2 地圖產生失敗：{' '.join(cmd)}\n{r.stderr or r.stdout}")
            print("  " + (r.stdout.strip().splitlines() or [""])[0][:160])
        self.nav2_dir = out

    def nav2_bringup(self, ns, wait=150.0):
        """等這隻狗的 Nav2 好了。啟動、失敗重開、執行中監看都在 docker/dog/nav2_up.sh（2026-12-07 從這裡搬出去：手動開也有，
        跑到一半節點掛掉也會重開）；這裡只看它的 log：「Nav2 好了」→ 好；「錯誤：Nav2 … 都沒起來」或 wait 秒（腳本最多 3 × 45 s）→ 失敗"""
        log = os.path.join(self.run.out, f"nav2_{ns}.log")
        deadline = time.time() + wait
        while time.time() < deadline:
            text = open(log, encoding="utf-8", errors="replace").read() if os.path.exists(log) else ""
            if "Nav2 好了" in text:
                m = re.search(r"Nav2 好了（第 (\d+) 次啟動）", text)
                if m and m.group(1) != "1":
                    print(f"  {ns} 的 Nav2 第 {m.group(1)} 次啟動才好")
                return True
            if "錯誤：Nav2" in text:
                break
            time.sleep(1.0)
        print(f"  ⚠ {ns} 的 Nav2 沒起來，這隻狗導航會失敗（看 nav2_{ns}.log）")
        return False

    def nav2_params(self, ns, speed):
        """一隻狗的 Nav2 參數（docker/dog/nav2_dog_params.yaml 換掉 {ns}、{map}、{keepout}、{speed}）→ 容器裡的路徑"""
        # 場景自己的參數（2026-12-14，8F 室內：docker/dog/nav2_dog_params_8f.yaml）；沒有就用共用的
        world = self.cfg["demo"]["world"]
        name = f"docker/dog/nav2_dog_params_{world}.yaml"
        if not os.path.exists(os.path.join(self.env.host_repo, name)):
            name = "docker/dog/nav2_dog_params.yaml"
        tpl = open(os.path.join(self.env.host_repo, name), encoding="utf-8").read()
        cdir = self.env.to_container(self.nav2_dir)
        text = tpl.replace("{ns}", ns).replace("{map}", f"{cdir}/map.yaml").replace("{keepout}", f"{cdir}/keepout.yaml") \
            .replace("{speed}", f"{float(speed):g}")
        path = os.path.join(self.nav2_dir, f"nav2_{ns}.yaml")
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(text)
        return self.env.to_container(path)

    def start_cameras(self, plan):
        """地面站這一端的模擬（cbba_gcs 跑 fixed_camera.py）：固定監視器（config 的 demo.fixed_cameras，[{id, x, y, radius}]）
        看到的火、人（入侵者），值班的巡檢需求（2026-11-28）。現場狀態寫在 world_now.json（pipeline_watch 每秒改寫）"""
        cams = self.cfg["demo"].get("fixed_cameras") or []
        plan["fixed_cameras"] = cams
        plan.setdefault("requests", [])
        plan.setdefault("intruders", [])
        self.world_file = os.path.join(self.run.out, "world_now.json")
        with open(self.world_file, "w", encoding="utf-8") as f:
            json.dump({}, f)
        hz = self.cfg["pipeline"].get("camera_hz", 2.0)
        # 室內場（2026-12-13，8F）：牆會擋監視器的視線（site-config/<場景>/map.yaml）
        world = self.cfg["demo"]["world"]
        wall_map = f" --map {self.env.repo}/site-config/{world}/map.yaml" if os.path.exists(
            os.path.join(self.env.host_repo, "site-config", world, "map.yaml")) else ""
        self.env.exec(self.gcs.gcs, f"exec python3 {self.env.repo}/docker/itest/fixed_camera.py --hz {hz}{wall_map} "
                      f"--world {self.env.to_container(self.world_file)} --cameras " + shlex.quote(json.dumps(cams)),
                      detach=True, log=f"{self.run.cout}/fixed_camera.log")
        if cams:
            print("  固定監視器：" + "、".join(f"{c['id']} ({c['x']:g}, {c['y']:g}) 半徑 {c['radius']:g} m" for c in cams))
        # 無人機機上相機看到人（2026-12-02，M3：track 跟會動的目標）：每台 uav 容器一支 onboard_person_sim.py
        radius = self.cfg["pipeline"].get("onboard_person_radius", 8.0)
        if radius > 0:
            for vid in [v for v in self.env.ids if not self.env.is_dog(v)]:
                ns = f"uav{vid}"
                self.env.exec(self.env.uav(vid), f"exec python3 {self.env.repo}/docker/itest/onboard_person_sim.py --ns {ns} "
                              f"--world {self.env.to_container(self.world_file)} --radius {radius:g} --hz {hz:g}",
                              detach=True, log=f"{self.run.cout}/onboard_person_{ns}.log")

    @staticmethod
    def intruder_at(q, now):
        """入侵者在 now 的位置（沿 path 以 speed 走，中途的點照 waits 站幾秒〔2026-12-14〕，走完停 stay 秒後離開）；
        還沒出現、已經離開 → None。和 intruder_actor.py 的 position 同一個算法"""
        t = now - q["t"]
        if t < 0:
            return None
        path, speed = q["path"], max(q.get("speed", 0.6), 0.05)
        waits = q.get("waits") or [0.0] * len(path)
        for i, (a, b) in enumerate(zip(path, path[1:])):
            seg = math.hypot(b[0] - a[0], b[1] - a[1]) / speed
            if t <= seg:
                k = t / seg if seg > 1e-6 else 1.0
                return a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k
            t -= seg
            w = waits[i + 1] if i + 2 < len(path) else 0.0   # 終點的停留看 stay
            if t <= w:
                return tuple(b[:2])
            t -= w
        return tuple(path[-1][:2]) if t <= q.get("stay", 10.0) else None

    def discoverer(self, ev, plan):
        """事件最早的偵測是誰：無人機 → 機號；狗 → "dogN"；固定監視器 → 監視器 id"""
        dets = [x for x in self.gcs.detections() if x["label"] == "fire" and x["x"] is not None and
                GcsPipeline.near(ev, x["x"], x["y"], 4.0)]
        if not dets:
            return "?"
        first = min(dets, key=lambda x: x["received"] or 1e18)
        dog_names = {q["id"]: f"dog{i + 1}" for i, q in enumerate(sorted(plan.get("dog") or [], key=lambda q: q["id"]))}
        if first["agent_id"] in self.env.ids:
            return first["agent_id"]
        if first["agent_id"] in dog_names:
            return dog_names[first["agent_id"]]
        return first["source"] or "camera"

    def dog_restart_watch(self, plan, t0):
        """狗的巡邏因為導航服務沒接單（NAV_NO_ACK）中止時重新開始（2026-11-30）。BT 在 dog 容器、Nav2 在 sim 容器：
        BT 已經發現服務、Nav2 還沒發現 BT 收回覆的端點時，第一個回覆會丟掉（Nav2 log 有 Begin navigating，BT 卻逾時）；
        伯宇的 BT 把它當內部錯誤、整個巡邏中止，等 /start_mission（s1 的 dog2 整場停在出生點）。
        /start_mission 是全域話題，正在跑任務的狗會忽略，只有中止的那隻重新載入原本的任務檔。每隻最多 3 次"""
        now = time.time()
        if now - getattr(self, "_restart_last", 0.0) < 3.0:
            return
        self._restart_last = now
        tries = self.__dict__.setdefault("_restart_tries", {})
        for u in plan.get("dog") or []:
            log = os.path.join(self.run.out, f"dog_bt_{u['ns']}.log")
            if tries.get(u["ns"], 0) >= 3 or not os.path.exists(log):
                continue
            text = open(log, encoding="utf-8", errors="replace").read()
            start, abort = text.rfind("▶ 任務「"), text.rfind("任務結束：POLICY_ABORT")
            if abort < 0 or abort < start or "NAV_NO_ACK" not in text[max(start, 0):abort + 200]:
                continue
            if tries.get((u["ns"], "at")) == abort:
                continue                      # 這次中止已經重發過，等它重新開始
            tries[(u["ns"], "at")] = abort
            tries[u["ns"]] = tries.get(u["ns"], 0) + 1
            self.env.exec(self.env.dog_container(u), "timeout 10 ros2 topic pub --once -w 1 /start_mission "
                          "std_msgs/msg/String \"{data: ''}\"", detach=True)
            self.reply(f"  {now - t0:5.1f} s  {u['ns']} 的巡邏因為導航沒接單中止 → 重發 /start_mission（第 {tries[u['ns']]} 次）")

    def pipeline_watch(self, plan, t0):
        now = time.time()
        if now - getattr(self, "pipe_last", 0.0) < 1.0:
            return
        self.pipe_last = now
        persons = []
        for q in plan.get("intruders") or []:
            p = self.intruder_at(q, now)
            if p is not None:
                persons.append(dict(name=q["name"], x=round(p[0], 2), y=round(p[1], 2), track=q["track"]))
                q.setdefault("log", []).append([now, round(p[0], 2), round(p[1], 2)])
        with open(self.world_file, "w", encoding="utf-8") as f:     # fixed_camera.py 讀這份
            json.dump({"fires": [dict(name=q["name"], x=q["x"], y=q["y"]) for q in plan["fires"]
                                 if q.get("spawned") and "x" in q and not q.get("handled")],
                       "persons": persons,
                       "requests": [dict(name=r["name"], x=r["x"], y=r["y"], platform=r.get("platform", ""))
                                    for r in plan.get("requests") or []],
                       "alarms": [dict(name=a["name"], alarm=a["alarm"], x=a["x"], y=a["y"])
                                  for a in plan.get("alarms") or [] if "resolved_t" not in a]}, f)
        self.all_events = self.gcs.events_now()
        self.fire_events = {k: v for k, v in self.all_events.items() if v.get("event_type") == "fire"}
        for q in plan["fires"]:      # 狗處理完（事件等值班看、或結案）：固定監視器不再報這個火
            if "x" in q and any(GcsPipeline.near(e, q["x"], q["y"], 4.0) and e.get("state") in ("AWAITING_REVIEW", "RESOLVED")
                                for e in self.fire_events.values()):
                q["handled"] = True
                q.setdefault("handled_t", now)       # 火的標記（Gazebo、2D）在這之後消失（2026-11-30）
        for a in plan.get("alarms") or []:     # 感測告警：自己的事件等值班看或結案 → 偵測器不再報、標記消失
            e = self.alarm_event(a)
            if "resolved_t" not in a and e and e.get("state") in ("AWAITING_REVIEW", "RESOLVED"):
                a["resolved_t"] = now
        for r in plan.get("requests") or []:   # 巡檢需求：自己的事件（最近的那個）結案 → 標記消失
            e = GcsPipeline.nearest_event(self.all_events.values(), r["x"], r["y"], 3.0)
            if "resolved_t" not in r and e and e.get("state") in ("AWAITING_REVIEW", "RESOLVED"):
                r["resolved_t"] = now
        logged = self.__dict__.setdefault("ground_logged", set())
        for eid, ev in self.fire_events.items():
            for role, tid in zip(ev.get("roles") or [], ev.get("task_ids") or []):
                tid = int(tid)
                if role not in self.GROUND_ROLES or not tid or tid in logged:
                    continue
                logged.add(tid)
                p = ev.get("position") or {}
                who = self.discoverer(ev, plan)
                msg = dict(task_id=tid, type=self.cfg["fields"]["ground_type"],
                           position=dict(x=float(p.get("x", 0.0)), y=float(p.get("y", 0.0)), z=0.0))
                with open(os.path.join(self.run.out, "events.jsonl"), "a", encoding="utf-8") as fh:
                    fh.write(json.dumps(dict(kind="new_task", uav=who, msg=msg, t=now, source="event_manager", event=eid,
                                             rule=ev.get("rule")), ensure_ascii=False) + "\n")
                name = who if isinstance(who, str) else f"uav{who}"
                self.reply(f"  {now - t0:5.1f} s  {name} 看到火 → 事件 {eid}（{ev.get('rule')}）→ 地面角色 {role} {tid:X}")

    def dog_watch(self, plan, t0):
        """狗也看得到火（2026-11-05 起模擬；2026-11-26 改成只送偵測）：狗離火 ≤ demo.dog_detect.radius m、持續 dwell 秒 →
        用狗的身分每 0.5 s 發一筆偵測（/<ns>/detection → 狗的 cbba_node → 閘道 → event_manager），直到那個火有事件、派了範本。
        只用狗的位置判斷（模擬雲台相機，不算遮蔽），狗的 BT 都不用改"""
        cfg = self.cfg["demo"].get("dog_detect") or {}
        radius = cfg.get("radius", 0.0)
        if radius <= 0 or not plan.get("dog"):
            return
        ev = self.run.events
        for e in ev[self.dog_ev_pos:]:
            if e["kind"] == "dog":
                self.dog_last[e["dog"]] = (e["x"], e["y"])
        self.dog_ev_pos = len(ev)
        names = {q["id"]: f"dog{i + 1}" for i, q in enumerate(sorted(plan["dog"], key=lambda q: q["id"]))}
        ns_of = {q["id"]: q["ns"] for q in plan["dog"]}
        spec = self.cfg["topics"]["detection"]
        sent = self.__dict__.setdefault("dog_det_sent", {})
        now = time.time()
        for f in plan["fires"]:
            if "x" not in f or not f.get("spawned"):
                continue
            if any(GcsPipeline.near(e, f["x"], f["y"], 4.0) and e.get("rule") for e in getattr(self, "fire_events", {}).values()):
                continue                    # 已經派了（誰報的都一樣）
            for dog_id, (x, y) in sorted(self.dog_last.items()):
                key = (f["name"], dog_id)
                if math.hypot(x - f["x"], y - f["y"]) > radius:
                    self.dog_seen.pop(key, None)
                    continue
                first = self.dog_seen.setdefault(key, now)
                if now - first < cfg.get("dwell", 1.0) or now - sent.get(key, 0.0) < 0.5:
                    continue
                if key not in sent:
                    self.reply(f"  {now - t0:5.1f} s  {names[dog_id]}（機號 {dog_id}）看到 {f['name']}（距離 "
                               f"{math.hypot(x - f['x'], y - f['y']):.1f} m）→ 送偵測給閘道")
                sent[key] = now
                fields = {"detector": "apriltag_fire", "source": f"{ns_of[dog_id]}/ptz_cam", "label": "fire", "score": 0.9,
                          "track_id": 0, "position_valid": True,   # 靠位置關聯（2026-11-27）
                          "position": {"x": float(f["x"]), "y": float(f["y"]), "z": 0.0}}
                self.run.send("pub", fields=fields, topic=spec["name"].format(ns=ns_of[dog_id], id=dog_id),
                              type=spec["type"], reliable=spec.get("reliable", True),
                              transient_local=spec.get("transient_local", False))

    def check_routine(self, plan, t0):
        """D5（例行巡邏，2026-11-26）：三台都在巡 G1～G3（每台至少到過一個巡邏點）；接過 CBBA 任務或人工指派的，
        最後一個任務結束後又回到巡邏點（有任務時切換、做完接著巡）"""
        run, res = self.run, self.res
        f_id = self.cfg["fields"]["task_id"]
        def visits(v, since):
            pts = (plan.get("routine_routes") or {}).get(str(v)) or plan["routine"]   # 這台自己的路線
            return sorted({q["name"] for e in run.events if e["kind"] == "pos" and e["uav"] == v and e["t"] >= since
                           for q in pts if math.hypot(e["x"] - q["x"], e["y"] - q["y"]) < 1.5})
        def ends_of(v):
            ends = [e["t"] for e in run.events if e["kind"] == "result" and e["uav"] == v and e["msg"].get(f_id)]
            return ends + [t for m in plan.get("manual") or [] if m.get("target") == f"uav{v}"
                           for t in [self.manual_done_t(m)] if t]
        # 做完任務後要時間回到巡邏（2026-12-03：入侵範本的空中角色做完 return_to_dock 會降落，自動起飛、爬升約 30 s 再飛回巡邏點；
        # 測試迴圈在任務都做完時就結束，馬上判會判成「沒有回到巡邏」）→ 最多再等 120 s
        failed_uav = (plan.get("uav_fail") or {}).get("uav")
        skip = {failed_uav, *(plan.get("uav_absent") or [])}
        run.until(lambda: all(v in skip or not ends_of(v) or visits(v, max(ends_of(v))) for v in self.env.ids), 120.0)
        rows, ok = [], True
        failed = (plan.get("uav_fail") or {}).get("uav")
        for v in self.env.ids:
            if v == failed:   # 情境故意讓它電量耗盡、返航（uav_fail，2026-12-04）：不會再巡
                rows.append(f"{self.env.name(v)} 模擬電量耗盡、返航（不算）")
                continue
            if v in (plan.get("uav_absent") or []):   # 缺席：停在起降板（2026-12-08）
                rows.append(f"{self.env.name(v)} 缺席、停在起降板（不算）")
                continue
            seen = visits(v, t0)
            ends = ends_of(v)
            back = visits(v, max(ends)) if ends else seen
            good = bool(seen) and bool(back)
            ok = ok and good
            rows.append(f"uav{v} 巡過 {','.join(seen) or '沒有'}" +
                        (f"；做了 {len(ends)} 個任務，最後一個結束後回到 {','.join(back) or '沒有回到巡邏'}" if ends else ""))
        res.add("D5", "例行巡邏：每台巡自己的路線，有任務時切換、做完接著巡", "PASS" if ok else "FAIL", "；".join(rows))

    # ------------------------------------------------------------------ 搶占（2026-12-11，m3_preempt）
    def dog_now(self, dog_id):
        """狗最近的位置（ros_bridge 的 dog 事件）"""
        for e in reversed(self.run.events):
            if e["kind"] == "dog" and e.get("dog") == dog_id and e.get("x") is not None:
                return e["x"], e["y"]
        return None

    def hold_state(self, cond, plan):
        """after_hold 的條件：值班需求 cond["of"] 的事件、它（第一個）角色的任務、現在拿著的狗、狗離需求點多遠"""
        req = next((r for r in plan.get("requests") or [] if r["name"] == cond.get("of")), None)
        if req is None:
            return None
        ev = GcsPipeline.nearest_event([e for e in self.gcs.events_now().values()
                                        if str(e.get("event_type", "")).endswith("inspection_request")], req["x"], req["y"])
        if ev is None:
            return None
        tids = [int(t) for t in ev.get("task_ids") or [] if int(t)]
        if not tids:
            return None
        f_id = self.cfg["fields"]["task_id"]
        holder = None
        last = {}
        for e in self.run.events:
            if e["kind"] == "dog_assigned":
                last[e["dog"]] = e["msg"].get(f_id, 0)
        for d, t in last.items():
            if t == tids[0]:
                holder = d
        xy = self.dog_now(holder) if holder is not None else None
        if xy is None:
            return None
        return dict(holder=holder, task_id=tids[0], xy=xy, target=(req["x"], req["y"]),
                    dist=math.hypot(xy[0] - req["x"], xy[1] - req["y"]))

    def dog_ids(self, plan):
        return [int(d["id"]) for d in plan.get("dog") or []]

    def free_grid(self, step=5.0, clear=2.0):
        """場地裡 5 m 格點中 Nav2 到得了的：離設備 clear 以上、不在禁狗區（gen_nav2_map 的障礙物、zones.geojson）；算一次就記著"""
        if getattr(self, "_free_grid", None) is not None:
            return self._free_grid
        self._free_grid = []
        try:
            sys.path.insert(0, os.path.join(self.env.host_repo, "docker/scripts"))
            import gen_nav2_map  # noqa: E402
            world = self.cfg["demo"]["world"]
            nm = (self.cfg.get("worlds", {}).get(world, {}).get("nav2_map") or {})
            obs = [shape for _, shape in gen_nav2_map.load_obstacles(
                os.path.join(self.env.host_repo, f"docker/gz/worlds/{world}_env.sdf.inc"), 1.0, 0.15,
                tuple(nm.get("obstacles", [])) if isinstance(nm, dict) else ())]
            zones = json.load(open(os.path.join(self.env.host_repo, "site-config", world, "zones.geojson"), encoding="utf-8"))
        except (OSError, ValueError, ImportError):
            return self._free_grid

        def inside(poly, x, y):
            c = False
            for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
                if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                    c = not c
            return c
        nodog = [f["geometry"]["coordinates"][0] for f in zones.get("features", [])
                 if "quadruped" in json.dumps((f.get("properties") or {}).get("no_entry", ""))]
        xs = [p[0] for f in zones.get("features", []) for p in f["geometry"]["coordinates"][0]]
        ys = [p[1] for f in zones.get("features", []) for p in f["geometry"]["coordinates"][0]]
        if not xs:
            return self._free_grid
        x = math.ceil(min(xs)) + 3.0
        while x <= max(xs) - 3.0:
            y = math.ceil(min(ys)) + 3.0
            while y <= max(ys) - 3.0:
                ring = [(x + dx, y + dy) for dx in (-clear, 0.0, clear) for dy in (-clear, 0.0, clear)]
                if not any(gen_nav2_map.occupied(o, px, py) for o in obs for px, py in ring) and \
                        not any(inside(z, px, py) for z in nodog for px, py in ring):
                    self._free_grid.append((x, y))
                y += step
            x += step
        return self._free_grid

    def spot_near_dog(self, xy, away_from=None, others=(), margin=5.0):
        """離狗最近、Nav2 一定到得了的點：場景的狗巡檢點與出生點（都在禁區、設備外）；離需求點 6 m 內的不用（要是另一個地方）。
        others（別隻狗的位置）：只挑這隻狗比每一隻別的狗都近 margin 以上的點；沒有 → None"""
        w = self.cfg.get("worlds", {}).get(self.cfg["demo"]["world"], {})
        # 只取座標（dog_patrol、dog_start 裡還有「_說明」之類的字串欄位）
        def is_xy(p):
            return isinstance(p, (list, tuple)) and len(p) >= 2 and all(isinstance(v, (int, float)) for v in p[:2])
        pts = [tuple(p[:2]) for k, route in (w.get("dog_patrol") or {}).items() if not k.startswith("_")
               and isinstance(route, list) for p in route if is_xy(p)]
        pts += [tuple(p[:2]) for k, p in (w.get("dog_start") or {}).items() if not k.startswith("_") and is_xy(p)]
        pts += self.free_grid()   # 地圖上的空地（2026-12-12：只有巡檢點時，旁邊常有別隻狗在巡，挑不到「明顯最近」的點）
        if away_from:
            pts = [p for p in pts if math.hypot(p[0] - away_from[0], p[1] - away_from[1]) >= 6.0] or pts
        if others:
            pts = [p for p in pts if math.hypot(p[0] - xy[0], p[1] - xy[1]) + margin <=
                   min(math.hypot(p[0] - o[0], p[1] - o[1]) for o in others)]
            if not pts:
                return None
        return min(pts, key=lambda p: math.hypot(p[0] - xy[0], p[1] - xy[1]))

    # ------------------------------------------------------------------ 能力故障與恢復（2026-12-12，m3_hw_fault）
    def capability_faults(self):
        """閘道發的 /gcs/capability_faults 每一則：[(收到的時刻, {機號: [能力]})]（ros2 topic echo 的 data 是 JSON）"""
        out = []
        try:
            text = open(os.path.join(self.run.out, "gcs_capability_faults.txt"), encoding="utf-8", errors="replace").read()
        except OSError:
            return out
        for m in re.finditer(r"data: '(\{.*?\})'", text):
            try:
                d = json.loads(m.group(1))
            except ValueError:
                continue
            out.append((float(d.get("t", 0.0)), {int(f["agent"]): list(f["capabilities"]) for f in d.get("faults", [])}))
        return out

    def fault_seen(self, cond):
        rows = self.capability_faults()
        return bool(rows) and cond.get("capability") in rows[-1][1].get(int(cond.get("agent", 0)), [])

    def restore_now(self, it, plan, t0):
        """值班確認修好了：/gcs/restore_capability（閘道送 CAPABILITY_RESTORE 給那台）"""
        now = time.time()
        it["done"] = True
        req = f"{{agent_id: {int(it['agent'])}, capability: '{it['capability']}'}}"
        r = self.env.exec(self.gcs.gcs, "ros2 service call /gcs/restore_capability swarm_interfaces/srv/RestoreCapability "
                          + shlex.quote(req))
        ok = "accepted=True" in r.stdout
        plan.setdefault("restores", []).append(dict(name=it["name"], agent=int(it["agent"]), capability=it["capability"],
                                                    t=now, accepted=ok))
        self.reply(f"  {now - t0:5.1f} s  值班：dog{it['agent']} 的 {it['capability']} 修好了 → 閘道下達恢復" +
                   ("" if ok else f"（沒送出：{r.stdout.strip()[-200:]}）"))

    def check_hw_fault(self, plan, t0):
        """HW1～HW4（2026-12-12，m3_hw_fault；情境有 hw_fault 時）：E_HW 的故障能力是「故障」狀態，不是拿掉——
          HW1 故障注入的那隻狗接到需要那個工具的告警 → 回報 E_HW → 告警交回、由別隻有同樣工具的狗做完
          HW2 閘道的 capability_faults 報了那隻狗的那個能力故障；故障期間需要它的告警（after_fault 的）不給那隻狗
          HW3 故障期間那隻狗照樣接不需要那個工具的任務（值班需求）
          HW4 值班從閘道下達恢復後，capability_faults 不再列它"""
        faults = (self.scenario or {}).get("hw_fault") or {}
        if not faults:
            return
        rows = self.capability_faults()
        for agent_s, modes in faults.items():
            agent = int(agent_s)
            cap = {"thermal": "thermal_camera", "zoom": "zoom", "rgb": "rgb_camera"}.get(modes[0], modes[0])
            h = f"dog{agent}"
            alarms = plan.get("alarms") or []
            # HW1：第一個需要這個工具的告警
            first = next((a for a in alarms if not a.get("after_fault")), None)
            hw1, why1 = False, "沒有告警"
            if first:
                ev = self.alarm_event(first)
                tids = [int(t) for t in (ev or {}).get("task_ids") or [] if int(t)]
                who = [w for t in tids for w in self.role_holders(t, first["t"])]
                done = any(self.role_done(t) for t in tids)
                hw1 = bool(who) and who[0] == h and len(who) > 1 and done
                why1 = (f"{first['name']}：{' → '.join(who) or '沒人'}，{'做完' if done else '沒做完'}"
                        + ("" if hw1 else f"（要先 {h}、回報 E_HW 後換別隻做完）"))
            self.res.add("HW1", "E_HW：故障的那隻狗交回告警，由別隻有同樣工具的狗做完", "PASS" if hw1 else "FAIL", why1)
            # HW2：故障狀態、故障期間的告警不給牠
            t_fault = next((t for t, f in rows if cap in f.get(agent, [])), None)
            later = [a for a in alarms if a.get("after_fault")]
            bad = []
            for a in later:
                ev = self.alarm_event(a)
                tids = [int(t) for t in (ev or {}).get("task_ids") or [] if int(t)]
                rest = [r for r in plan.get("restores") or [] if r["agent"] == agent]
                until = rest[0]["t"] if rest else 1e18
                if any(w == h for t in tids for w in self.role_holders(t, a["t"])) and a["t"] < until:
                    bad.append(a["name"])
            hw2 = t_fault is not None and not bad
            self.res.add("HW2", "故障狀態：閘道列出故障的能力；故障期間需要它的告警不給那隻狗", "PASS" if hw2 else "FAIL",
                         (f"capability_faults 在開始後 {t_fault - t0:.1f} s 列出 {h} 的 {cap}" if t_fault else
                          f"capability_faults 沒有列出 {h} 的 {cap}") +
                         ("" if not later else f"；故障期間的 {'、'.join(a['name'] for a in later)} " +
                          (f"派給了 {h}：{'、'.join(bad)}" if bad else f"都沒給 {h}")))
            # HW3：故障期間照樣做不需要那個工具的任務（值班需求）
            reqs = [r for r in plan.get("requests") or [] if r.get("during_fault")]
            got = []
            for r in reqs:
                ev = GcsPipeline.nearest_event([e for e in self.gcs.events_now().values()
                                                if str(e.get("event_type", "")).endswith("inspection_request")], r["x"], r["y"])
                tids = [int(t) for t in (ev or {}).get("task_ids") or [] if int(t)]
                got += [w for t in tids for w in self.role_holders(t, r["t"])]
            hw3 = (not reqs) or h in got
            self.res.add("HW3", "故障期間照樣接不需要那個工具的任務", "PASS" if hw3 else "FAIL",
                         ("沒有故障期間的值班需求" if not reqs else f"故障期間的需求由 {'、'.join(got) or '沒人'} 接（要有 {h}）"))
            # HW4：恢復後不再列出
            rest = [r for r in plan.get("restores") or [] if r["agent"] == agent]
            if rest:
                cleared = next((t for t, f in rows if t >= rest[0]["t"] - 1.0 and cap not in f.get(agent, [])), None)
                self.res.add("HW4", "恢復：值班從閘道下達後，capability_faults 不再列出", "PASS" if cleared else "FAIL",
                             (f"下達後 {cleared - rest[0]['t']:.1f} s 恢復" if cleared else "下達後沒有恢復") +
                             ("" if rest[0]["accepted"] else "（服務沒有接受）"))

    def check_preempt(self, plan):
        """P1（2026-12-11，m3_preempt）：情境的告警有 after_hold＋expect 時，看觸發時拿著需求的那隻狗「實際的執行順序」
        （它的 current_task 依序換成什麼）：
          expect "preempt"：需求還沒做完，牠就先切去做告警（高優先級搶占），需求之後由某隻狗做完
          expect "keep"：牠已接近需求點（commit_radius 內）→ 需求做完之前不切走（告警由誰接、排在後面都可以）
        2026-12-11 第一版要求 keep 時告警一定給別隻狗——太嚴：那隻狗幾秒就做完、又最近，排在後面接是合理的分配"""
        f_id = self.cfg["fields"]["task_id"]
        rows, ok = [], True
        fired = {a["name"] for a in plan.get("alarms") or []}
        for it in (self.scenario or {}).get("alarms") or []:
            if it.get("expect") and it.get("name") not in fired:   # 條件一直沒成立：沒測到，不能當成通過
                ok = False
                rows.append(f"✗ {it['name']}：觸發條件一直沒成立（after_hold {it.get('after_hold')}），沒測到")
        for a in plan.get("alarms") or []:
            if not a.get("expect") or a.get("holder") is None:
                continue
            ev = self.alarm_event(a)
            atids = {int(t) for t in (ev or {}).get("task_ids") or [] if int(t)}
            k_task = a["holder_task"]
            seq = [(e["t"], e["msg"].get(f_id, 0)) for e in self.run.events
                   if e["kind"] == "dog_assigned" and e.get("dog") == a["holder"] and e["t"] >= a["t"] - 1.0]
            k_done_t = min((e["t"] for e in self.run.events if
                            (e["kind"] == "closed" and e["msg"].get(f_id) == k_task and int(e["msg"].get("status", 0)) == 1)),
                           default=None)
            # 需求做完之前，牠有沒有切去做告警
            switched = any(tid in atids and (k_done_t is None or t < k_done_t) for t, tid in seq)
            a_holders = [h for t in atids for h in self.role_holders(t, a["t"])]
            r_done = self.role_done(k_task)
            h = f"dog{a['holder']}"
            if a["expect"] == "preempt":
                good = switched and r_done
                why = (f"{a['name']}：{h} 在需求做完之前{'切去做告警（搶占）' if switched else '沒有切走（沒搶占）'}；"
                       f"告警由 {' → '.join(a_holders) or '沒人'} 做；被搶的需求之後 {'做完' if r_done else '沒做完'}")
            else:
                good = not switched and r_done
                why = (f"{a['name']}：{h} 已接近需求點，{'沒被搶、先把需求做完' if not switched else '被搶走了'}"
                       f"（需求 {'做完' if r_done else '沒做完'}）；告警由 {' → '.join(a_holders) or '沒人'} 做")
            ok = ok and good
            rows.append(("✓ " if good else "✗ ") + why)
        if rows:
            self.res.add("P1", "搶占：高優先級的告警搶走執行中的巡檢需求；接近目標（commit_radius）後不被搶",
                         "PASS" if ok else "FAIL", "；".join(rows))

    def role_done(self, tid):
        """這個角色的任務做完：有人回報成功，或 task_closed 的 status DONE"""
        f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
        return any((e["kind"] == "result" and e["msg"].get(f_id) == tid and e["msg"].get(f_ok) is True) or
                   (e["kind"] == "closed" and e["msg"].get(f_id) == tid and int(e["msg"].get("status", 0)) == 1)
                   for e in self.run.events)

    # ------------------------------------------------------------------ 事件的檢查（2026-11-30）
    # 使用者：情境檔只提供「今天發生什麼」（火、入侵者、值班需求），不限制規劃器用哪一套；檢查照系統實際產生的事件來判斷，
    # 不照事件種類寫死（原本 D2～D4 火警、D8 巡檢需求、D9 入侵各寫一套，還因為「有火才放狗」漏掉狗）。
    #   E1 偵測：情境放的每個火、入侵者、需求，有沒有變成事件（位置對得上，種類不限）
    #   E2 處置：event_manager 的每一個事件——規劃器選的範本、各角色誰接、最後狀態；必要角色做完（或事件結案、等值班、
    #            降級後子事件處理好）→ PASS；升級沒有人接手、角色等不到人、到結束還在處理 → FAIL

    def role_holders(self, tid, t0):
        """這個角色做過的載具（uavN、dogN），照第一次拿到的時間排（換過人時看得出順序）"""
        f_id = self.cfg["fields"]["task_id"]
        first = {}
        for e in self.run.events:
            if e["kind"] in ("assigned", "dog_assigned") and e["msg"].get(f_id) == tid and e["t"] >= t0:
                who = f"uav{e['uav']}" if e["kind"] == "assigned" else f"dog{e['dog']}"
                first.setdefault(who, e["t"])
        return sorted(first, key=first.get)

    def optional_roles(self):
        """範本裡的 optional 角色：{範本: {角色}}（site-config/<場景>/event_rules.yaml，event_manager 用的同一份）"""
        if not hasattr(self, "_optional"):
            path = os.path.join(self.env.host_repo, "site-config", self.cfg["demo"]["world"], "event_rules.yaml")
            self._optional = {}
            try:
                doc = yaml.safe_load(open(path, encoding="utf-8")) or {}
                for name, r in (doc.get("rules") or doc).items():
                    if isinstance(r, dict):
                        self._optional[name] = {x.get("role") for x in r.get("roles") or [] if x.get("optional")}
            except (OSError, yaml.YAMLError):
                pass
        return self._optional

    def awaited_roles(self):
        """範本裡有別的角色在等它的角色：{範本: {角色}}（steps 的 wait_for 指到它，或 coupling.precedence 排在前面）。
        A1 用（2026-12-15）：範本規定了「等無人機定位」才檢查交接；沒規定順序（8F 照伯宇的規則）就只記錄"""
        if not hasattr(self, "_awaited"):
            path = os.path.join(self.env.host_repo, "site-config", self.cfg["demo"]["world"], "event_rules.yaml")
            self._awaited = {}
            try:
                doc = yaml.safe_load(open(path, encoding="utf-8")) or {}
                for name, r in (doc.get("rules") or doc).items():
                    if not isinstance(r, dict):
                        continue
                    got = set()
                    for x in r.get("roles") or []:
                        for st in x.get("steps") or []:
                            for w in st.get("wait_for") or []:
                                if isinstance(w, dict) and w.get("role"):
                                    got.add(w["role"])
                    prec = (r.get("coupling") or {}).get("precedence") or []
                    got.update(prec[:-1] if prec and isinstance(prec[0], str) else [])
                    self._awaited[name] = got
            except (OSError, yaml.YAMLError):
                pass
        return self._awaited

    def check_first_seen(self, plan):
        """E3（2026-12-03）：每個入侵者只成立一個事件（不同機器人、監視器斷斷續續看到同一個走動的人，要併成同一個事件，不能重複派遣；
        20261203_152047_demo、171454_demo 同一個入侵者成立了 2、3 個事件）。誰先看到（gcs_detections.txt）、還有誰看到只列出來、
        不判斷：無人機剛好巡過就是無人機先發現，這是對的（使用者 12/04：不要為了測「狗先看到」去挑位置）"""
        people = [q for q in plan.get("intruders") or [] if not q.get("bystander")]
        if not people:
            return
        # 只算有派遣過的（有範本）：證據消退的候選（REJECTED）、只記錄的（LOGGED）沒有派人，不是重複派遣
        # （2026-12-07：入侵者走離 ev_1 最後的位置 > 18 m，成立一個候選、很快 REJECTED，原本被算成 2 個事件）
        events = [e for e in self.gcs.events_now().values()
                  if e.get("event_type") == "perimeter_intrusion" and "-fb" not in str(e.get("event_id", "")) and
                  e.get("rule") and e.get("state") not in ("CANDIDATE", "REJECTED", "LOGGED")]
        try:
            docs = [d for d in yaml.safe_load_all(open(self.gcs.detection_file, encoding="utf-8")) if isinstance(d, dict)]
        except (OSError, yaml.YAMLError):
            docs = []

        def near_path(pts, x, y, r):
            for (ax, ay), (bx, by) in zip(pts, pts[1:] or pts):
                dx, dy = bx - ax, by - ay
                L = dx * dx + dy * dy
                k = 0.0 if L == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
                if math.hypot(x - (ax + k * dx), y - (ay + k * dy)) <= r:
                    return True
            return False
        rows, ok = [], True
        for q in people:
            pts = q["path"]
            mine = sorted(e["event_id"] for e in events
                          if near_path(pts, (e.get("position") or {}).get("x", 1e9), (e.get("position") or {}).get("y", 1e9), 5.0))
            hits = sorted((d["received"]["sec"] + d["received"]["nanosec"] * 1e-9, d.get("source", "")) for d in docs
                          if d.get("label") == "person" and d.get("position_valid") and
                          near_path(pts, d["position"]["x"], d["position"]["y"], 3.0))
            seen = ""
            if hits:
                others = sorted({h[1] for h in hits} - {hits[0][1]})
                seen = f"；第一筆偵測 {hits[0][1]}（出現後 {hits[0][0] - q['t']:.1f} s）" + (f"，之後也有 {', '.join(others)}" if others else "")
            if len(mine) > 1:
                ok = False
            rows.append(f"{q['name']}：{len(mine)} 個事件（{', '.join(mine) or '沒有'}）" + seen +
                        ("【重複派遣】" if len(mine) > 1 else ""))
        self.res.add("E3", "每個入侵者只成立一個事件", "PASS" if ok else "FAIL", "；".join(rows))

    def check_dog_spacing(self, t0):
        """Z2（2026-12-03）：兩隻狗的機身沒有重疊（中心距離 ≥ 2 × 機身半徑）。20261203_130045_demo：dog1 巡邏回 A1 時開進站在
        同一點（入侵的 front 觀察點）的 dog2，最近 0.15 m——模擬的 Nav2 原本看不到別隻狗（B 模式加了模擬光達 others_scan）"""
        radius = float((self.cfg.get("dog") or {}).get("footprint_radius", 0.45))
        track = {}
        for e in self.run.events:
            if e["kind"] == "dog" and e.get("x") is not None:
                track.setdefault(e["dog"], []).append((e["t"], e["x"], e["y"]))
        if len(track) < 2:
            return
        best = None
        ids = sorted(track)
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                tb = track[b]
                k = 0
                for t, x, y in track[a]:   # 同一個時刻（±0.3 s）的位置
                    while k + 1 < len(tb) and tb[k + 1][0] <= t:
                        k += 1
                    for j in (k, k + 1):
                        if j < len(tb) and abs(tb[j][0] - t) <= 0.3:
                            d = math.hypot(x - tb[j][1], y - tb[j][2])
                            if best is None or d < best[0]:
                                best = (d, a, b, t)
        if best is None:
            return
        names = {q: f"dog{i + 1}" for i, q in enumerate(ids)}
        self.res.add("Z2", "狗之間：機身沒有重疊", "PASS" if best[0] >= 2 * radius else "FAIL",
                     f"最近 {best[0]:.2f} m（{names[best[1]]}–{names[best[2]]}，開始後 {best[3] - t0:.1f} s；門檻 2 × 機身半徑 "
                     f"{2 * radius:.2f} m）")

    def check_dog_zones(self):
        """Z1（2026-11-30，使用者：禁區的效果要看得出來）：狗整場沒有進入禁狗區（zones.geojson 的 no_entry 含 quadruped）。
        2026-11-30 發現 Nav2 的禁區遮罩沒送到（話題名稱），狗走進 Z_HV_B、Z_HV_C，報告卻全過"""
        path = os.path.join(self.env.host_repo, "site-config", self.cfg["demo"]["world"], "zones.geojson")
        try:
            feats = json.load(open(path, encoding="utf-8")).get("features", [])
        except (OSError, ValueError):
            return
        zones = [(f["properties"].get("id", "?"), [(p[0], p[1]) for p in f["geometry"]["coordinates"][0]])
                 for f in feats if "quadruped" in (f.get("properties") or {}).get("no_entry", [])]
        if not zones:
            return

        def inside(x, y, ring):
            hit = False
            for (x1, y1), (x2, y2) in zip(ring, ring[1:] + ring[:1]):
                if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                    hit = not hit
            return hit

        def edge(x, y, ring):
            best = float("inf")
            for (ax, ay), (bx, by) in zip(ring, ring[1:] + ring[:1]):
                dx, dy = bx - ax, by - ay
                L = dx * dx + dy * dy
                k = 0.0 if L == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
                best = min(best, math.hypot(x - (ax + k * dx), y - (ay + k * dy)))
            return best
        # 整個機身（2026-11-30 使用者：footprint 都不能壓進禁區）：中心在區外、離邊線 ≥ 機身半徑（Nav2 的 robot_radius）
        radius = float((self.cfg.get("dog") or {}).get("footprint_radius", 0.45))
        hits, closest = {}, None
        n = 0
        for e in self.run.events:
            if e["kind"] != "dog" or e.get("x") is None:
                continue
            n += 1
            for zid, ring in zones:
                d = -1.0 if inside(e["x"], e["y"], ring) else edge(e["x"], e["y"], ring)
                if closest is None or d < closest[0]:
                    closest = (d, e.get("dog"), zid)
                if d < radius:
                    h = hits.setdefault((e.get("dog"), zid), {"n": 0, "x": e["x"], "y": e["y"], "d": d})
                    h["n"] += 1
                    h["d"] = min(h["d"], d)
        if not n:
            return
        self.res.add("Z1", f"禁區：狗的整個機身（半徑 {radius:g} m）都沒有壓進禁狗區", "FAIL" if hits else "PASS",
                     "；".join(f"dog{d} 壓進 {z}（{h['n']} 筆位置；" +
                              ("機身中心在區內" if h["d"] < 0 else f"離邊線最近 {h['d']:.2f} m") +
                              f"，例如 ({h['x']:.1f}, {h['y']:.1f})）" for (d, z), h in sorted(hits.items()))
                     if hits else f"{len(zones)} 個禁狗區、狗的 {n} 筆位置：機身都在外面" +
                     (f"（最靠近：dog{closest[1]} 離 {closest[2]} 邊線 {closest[0]:.2f} m）" if closest else ""))

    def check_dog_equipment(self):
        """Z3（2026-12-10）：B 模式（--dog nav2）狗的機身沒有壓進設備。障礙和 Nav2 的靜態地圖同一套（gen_nav2_map.py 的
        load_obstacles：底部 < 1 m、頂部 > 0.15 m，加 worlds.<場景>.nav2_map.obstacles），所以鋼構棚頂、平放的起降板不算。
        2026-12-09 發現 Nav2 的 use_maximum 放錯層，設備不在 costmap 裡、狗穿過 TB2、TA5，Z1 只看禁狗區所以沒抓到"""
        if getattr(self.env, "dog_mode", "fake") != "nav2":
            return                         # 假狗、方塊身體照直線走（測試用），不檢查
        world = self.cfg["demo"]["world"]
        try:
            sys.path.insert(0, os.path.join(self.env.host_repo, "docker", "scripts"))
            import gen_nav2_map  # noqa: E402
            nm = self.cfg.get("worlds", {}).get(world, {}).get("nav2_map") or {}
            obstacles = gen_nav2_map.load_obstacles(
                os.path.join(self.env.host_repo, f"docker/gz/worlds/{world}_env.sdf.inc"), 1.0, 0.15,
                tuple(nm.get("obstacles", [])))
        except (OSError, ImportError) as ex:
            self.res.add("Z3", "設備：狗的機身沒有壓進設備", "INFO", f"讀不到障礙：{ex}")
            return
        radius = float((self.cfg.get("dog") or {}).get("footprint_radius", 0.45))

        def gap(shape, x, y):
            """點到障礙邊緣的距離（在裡面是負的）"""
            if shape[0] == "cyl":
                return math.hypot(x - shape[1], y - shape[2]) - shape[3]
            _, cx, cy, yaw, hx, hy = shape
            dx, dy = x - cx, y - cy
            lx = abs(dx * math.cos(yaw) + dy * math.sin(yaw)) - hx
            ly = abs(-dx * math.sin(yaw) + dy * math.cos(yaw)) - hy
            if lx <= 0 and ly <= 0:
                return max(lx, ly)
            return math.hypot(max(lx, 0.0), max(ly, 0.0))
        hits, closest, n = {}, None, 0
        for e in self.run.events:
            if e["kind"] != "dog" or e.get("x") is None:
                continue
            n += 1
            for name, shape in obstacles:
                d = gap(shape, e["x"], e["y"])
                if closest is None or d < closest[0]:
                    closest = (d, e.get("dog"), name)
                if d < radius:
                    h = hits.setdefault((e.get("dog"), name), {"n": 0, "x": e["x"], "y": e["y"], "d": d})
                    h["n"] += 1
                    h["d"] = min(h["d"], d)
        if not n:
            return
        self.res.add("Z3", f"設備：狗的整個機身（半徑 {radius:g} m）沒有壓進設備", "FAIL" if hits else "PASS",
                     "；".join(f"dog{d} 壓進 {o}（{h['n']} 筆位置；" +
                              ("機身中心在設備裡" if h["d"] < 0 else f"離邊緣最近 {h['d']:.2f} m") +
                              f"，例如 ({h['x']:.1f}, {h['y']:.1f})）" for (d, o), h in sorted(hits.items()))
                     if hits else f"{len(obstacles)} 個設備、狗的 {n} 筆位置：機身都在外面" +
                     (f"（最靠近：dog{closest[1]} 離 {closest[2]} {closest[0]:.2f} m）" if closest else ""))

    def start_load_sampler(self):
        """主機的負載（2026-12-10）：每秒記 CPU 使用率（/proc/stat）、load average、可用記憶體 → load.csv。
        容器共用主機的核心，看的是全部（Gazebo、三台 PX4、三套 Nav2、錄影…）。L1 拿來對照 Nav2 等不到接單的次數"""
        self.load = []
        path = os.path.join(self.run.out, "load.csv")

        def cpu():
            v = [int(x) for x in open("/proc/stat").readline().split()[1:8]]
            return sum(v), v[3] + v[4]          # 全部、閒置（idle＋iowait）

        def loop():
            last = cpu()
            with open(path, "w") as fh:
                fh.write("t,cpu_pct,load1,mem_avail_mb\n")
                while not getattr(self, "load_stop", False):
                    time.sleep(1.0)
                    try:
                        now = cpu()
                        busy = 100.0 * (1.0 - (now[1] - last[1]) / max(now[0] - last[0], 1))
                        last = now
                        load1 = float(open("/proc/loadavg").read().split()[0])
                        mem = next((int(l.split()[1]) // 1024 for l in open("/proc/meminfo") if l.startswith("MemAvailable")), 0)
                    except (OSError, ValueError):
                        continue
                    self.load.append((time.time(), busy, load1, mem))
                    fh.write(f"{time.time():.1f},{busy:.1f},{load1:.2f},{mem}\n")
                    fh.flush()
        threading.Thread(target=loop, daemon=True).start()
        # 各容器的 UDP 丟包（2026-12-11，docs/nav2_udp_drop_analysis.md）：主機端 udp_sampler.py 讀各容器的 /proc，
        # 不加訂閱者；L1 印這一輪的 RcvbufErrors 增量、丟最多的程式，細節寫 udp_report.md
        self.udp_t0 = time.time()
        self.udp_proc = subprocess.Popen([sys.executable, os.path.join(HERE, "udp_sampler.py"), "record",
                                          os.path.join(self.run.out, "udp")],
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        # Gazebo 的 real-time factor（gz_rtf.sh，sim 容器每 5 s 讀 /world/<世界>/stats）
        self.env.exec(self.env.sim(), f"exec bash {self.env.repo}/docker/itest/gz_rtf.sh {self.cfg['demo']['world']}",
                      detach=True, log=f"{self.run.cout}/gz_rtf.log")

    def check_load(self):
        """L1（2026-12-10）：主機負載和 Nav2「等不到 controller_server 接單」的次數（INFO，不判對錯）。
        20261210_154852_demo：rear 的狗走到一半等不到接單 → 回報失敗 → 整組降級；懷疑是負載（三套 Nav2＋Gazebo＋錄影同一台）"""
        self.load_stop = True
        self.env.pkill(self.env.sim(), "gz_rtf.sh")
        udp_txt = self.udp_summary()
        rtf = []
        try:
            for line in open(os.path.join(self.run.out, "gz_rtf.log"), encoding="utf-8", errors="replace"):
                parts = line.split()
                if len(parts) == 2:
                    rtf.append(float(parts[1]))
        except (OSError, ValueError):
            pass
        rtf = [v for v in rtf if v > 0.0]
        rows = list(getattr(self, "load", []))
        if not rows:
            return
        cpus = sorted(r[1] for r in rows)
        loads = [r[2] for r in rows]
        p95 = cpus[min(len(cpus) - 1, int(0.95 * len(cpus)))]
        timeouts = 0
        for path in glob.glob(os.path.join(self.run.out, "nav2_*.log")):
            timeouts += sum(1 for line in open(path, encoding="utf-8", errors="replace")
                            if "Timed out while waiting for action server to acknowledge goal request" in line)
        navfail = 0
        for path in glob.glob(os.path.join(self.run.out, "dog_bt_*.log")):
            navfail += sum(1 for line in open(path, encoding="utf-8", errors="replace") if "NAV_FAILED(0)" in line and "Nav2 回報" in line)
        self.res.add("L1", "主機負載與 Nav2 等不到接單", "INFO",
                     f"{'不開視窗' if getattr(self, 'headless', False) else '開視窗'}；CPU 平均 {sum(cpus) / len(cpus):.0f} %、"
                     f"P95 {p95:.0f} %、最高 {cpus[-1]:.0f} %（{os.cpu_count()} 核）；load average 平均 {sum(loads) / len(loads):.1f}、"
                     f"最高 {max(loads):.1f}；可用記憶體最低 {min(r[3] for r in rows)} MB；Nav2 等不到接單 {timeouts} 次、"
                     f"狗 BT 的 NAV_FAILED(0) {navfail} 次；Gazebo real-time factor " +
                     (f"平均 {sum(rtf) / len(rtf):.2f}、最低 {min(rtf):.2f}（{len(rtf)} 筆，gz_rtf.log）" if rtf else "沒有讀到（看 gz_rtf.log）") +
                     f"（{len(rows)} 秒的紀錄，load.csv）" + udp_txt)

    def udp_summary(self):
        """停 udp_sampler、算這一輪各容器的 RcvbufErrors 增量（L1 的一段文字；細節 udp_report.md）"""
        proc = getattr(self, "udp_proc", None)
        if proc is None:
            return ""
        proc.terminate()
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()
        try:
            import udp_sampler
            st = udp_sampler.window_stats(udp_sampler.load(os.path.join(self.run.out, "udp")), self.udp_t0, time.time())
        except (OSError, ValueError, KeyError) as e:
            return f"；UDP 丟包沒有算出來（{e}）"
        with open(os.path.join(self.run.out, "udp_report.md"), "w", encoding="utf-8") as fh:
            fh.write(udp_sampler.fmt_window("這一輪", st, top=15))
        cont = st["containers"]
        parts = [f"{c.replace('cbba_', '')} {e}（{100.0 * e / max(i + e, 1):.2f} %）" for c, (i, e) in sorted(cont.items()) if e]
        procs = udp_sampler.by_process(st["socks"])[:3]
        # CBBA 降級的 log（各台 cbba_node 的輸出都在 run.out 的 *.log；鄰居不參與在無人機降落、缺席時也會出現，對照情境看）
        cb = {k: 0 for k in ("鄰居不參與", "持有者失聯", "同機號衝突", "時鐘偏差")}
        needles = {"不參與出價": "鄰居不參與", "失聯：先鎖著": "持有者失聯", "同機號衝突": "同機號衝突", "時鐘：機號": "時鐘偏差"}
        for path in glob.glob(os.path.join(self.run.out, "*.log")):
            for line in open(path, encoding="utf-8", errors="replace"):
                for n, k in needles.items():
                    if n in line:
                        cb[k] += 1
        cbt = "、".join(f"{k} {v}" for k, v in cb.items() if v) or "0"
        return ("；UDP 丟包（RcvbufErrors）" + ("、".join(parts) if parts else "全部 0") +
                ("；丟最多的程式 " + "、".join(f"{c.replace('cbba_', '')}:{lab} {v}" for v, c, lab in procs) if procs else "") +
                f"；CBBA 降級的 log {cbt}（udp_report.md）")

    def check_alarm_assign(self, plan):
        """C1（2026-12-10，s4：狗各有專長）：情境的 expect_assign {"告警名稱": 機號}——那件事的角色要由有那個能力的狗做完
        （CBBA 的能力過濾：required_capabilities ⊆ 可用能力）。執行者照 role_holders（狗拿到任務的紀錄）"""
        want = (self.scenario or {}).get("expect_assign") or {}
        if not want:
            return
        rows, ok = [], True
        for a in plan.get("alarms") or []:
            if a["name"] not in want:
                continue
            e = self.alarm_event(a)
            tids = [int(t) for t in (e or {}).get("task_ids") or [] if int(t)]
            holders = [h for t in tids for h in self.role_holders(t, 0.0)]
            states = (e or {}).get("role_states") or []
            good = e is not None and bool(holders) and set(holders) == {f"dog{int(want[a['name']])}"} and \
                bool(states) and all(st == "DONE" for st in states)
            ok = ok and good
            rows.append(f"{a['name']}（{self.ALARMS[a['alarm']]}）→ " +
                        (f"{e.get('rule')}：{', '.join(holders) or '沒人接'}、{'/'.join(states) or '沒有角色'}" if e else "沒有事件") +
                        f"（要 dog{want[a['name']]}）")
        self.res.add("C1", "能力分工：每件事由有那個能力的狗做完", "PASS" if ok else "FAIL", "；".join(rows))

    def check_detection(self, plan, t0):
        """E1：情境放的每個火、入侵者、值班需求，都有對得上的事件（事件種類由偵測、event_manager 決定，這裡不限）"""
        events = list(self.gcs.events_now().values())

        def near_any(pts, r):
            return [e for e in events if any(GcsPipeline.near(e, x, y, r) for x, y in pts)]

        def path_pts(path, step=1.0):
            out = []
            for a, b in zip(path, path[1:]):
                n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
                out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]
            return out
        stimuli = [(f["name"], "火", [(f["x"], f["y"])], 4.0, f) for f in plan["fires"] if "x" in f and f.get("spawned")]
        stimuli += [(q["name"], "入侵者", path_pts(q["path"]), 5.0, q) for q in plan.get("intruders") or []
                    if not q.get("bystander")]
        stimuli += [(r["name"], "值班需求", [(r["x"], r["y"])], 3.0, r) for r in plan.get("requests") or []]
        stimuli += [(a["name"], self.ALARMS.get(a["alarm"], "告警"), [(a["x"], a["y"])], 4.0, a) for a in plan.get("alarms") or []]
        if not stimuli:
            return
        rows, ok = [], True
        for name, kind, pts, r, q in stimuli:
            evs = near_any(pts, r)
            if not evs:
                ok = False
                hint = "（看 fixed_camera.log、node_events.log）" if kind != "火" else "（沒有人看到：看偵測範圍、巡邏路線）"
                rows.append(f"{name}（{kind}）：沒有事件{hint}")
                continue
            # 最近的那個（2026-12-08：任務點太近的 I1～I3 相距 1.5 m，3 m 內三個事件都對得上，原本都取到 ev_1）
            def dist(e):
                p = e.get("position") or {}
                return min(math.hypot(float(p.get("x", 1e9)) - x, float(p.get("y", 1e9)) - y) for x, y in pts)
            e = min(evs, key=dist)
            lag = f"，{q['reported_t'] - q['spawned']:.1f} s 後派出角色" if q.get("reported_t") and q.get("spawned") else ""
            rows.append(f"{name}（{kind}）→ 事件 {e['event_id']}（{e.get('event_type')}，來源 "
                        f"{'、'.join(e.get('sources') or []) or '?'}{lag}）")
        self.res.add("E1", "偵測：現場發生的事（火、入侵者、值班需求）都變成事件", "PASS" if ok else "FAIL", "；".join(rows))

    def check_events(self, plan, t0):
        """E2：event_manager 的每一個事件都處理好（照實際選的範本、角色，不照事件種類寫死）"""
        events = self.gcs.events_now()
        if not events:
            return
        optional = self.optional_roles()
        fine = ("RESOLVED", "AWAITING_REVIEW")
        not_dispatched = ("LOGGED", "REJECTED", "MERGED", "EXPIRED")
        busy = ("CANDIDATE", "VERIFYING", "CONFIRMED", "NEEDS_CHECK", "DISPATCHED", "ON_SITE", "EXECUTING")

        def role_ok(rule, role, tid, st):
            if tid and (st == "DONE" or self.role_done(tid)):
                return True
            return role in optional.get(rule, set()) and st in ("SKIPPED", "CANCELLED", "DONE", "PLANNED")

        def handled(e, depth=0):
            st = e.get("state")
            roles = list(zip(e.get("roles") or [], [int(t) for t in e.get("task_ids") or []], e.get("role_states") or []))
            if st in fine or st in not_dispatched:
                return True
            if st == "ESCALATED":      # 降級：子事件（fallback）處理好就算
                return depth < 3 and any(c in events and handled(events[c], depth + 1) for c in e.get("children") or [])
            if st in busy:
                return bool(roles) and all(role_ok(e.get("rule"), r, t, s) for r, t, s in roles)
            return False
        rows, ok = [], True
        for eid in sorted(events):
            e = events[eid]
            roles = list(zip(e.get("roles") or [], [int(t) for t in e.get("task_ids") or []], e.get("role_states") or []))
            parts = []
            for r, t, s in roles:
                who = " → ".join(self.role_holders(t, t0)) if t else ""
                opt = "（optional）" if r in optional.get(e.get("rule"), set()) else ""
                # 事件進到等值班（AWAITING_REVIEW）之後 event_manager 不再更新角色狀態：照任務實際的回報寫
                shown = f"DONE，事件紀錄停在 {s}" if s != "DONE" and t and self.role_done(t) else s
                parts.append(f"{r}{opt}→{who or '沒人接'}（{shown}）")
            good = handled(e)
            ok = ok and good
            rows.append(f"{eid} {e.get('event_type')}：範本 {e.get('rule') or '—'}、{e.get('state')}" +
                        (f"（{e.get('reason')}）" if not good and e.get("reason") else "") +
                        (f"；{', '.join(parts)}" if parts else "") +
                        (f"；降級 → {', '.join(e.get('children'))}" if e.get("children") else "") +
                        ("" if good else "【沒處理好】"))
        self.res.add("E2", "處置：每個事件照規劃器選的範本派出角色、做完", "PASS" if ok else "FAIL", "；".join(rows))

    def uav_fail_watch(self, plan, t0, sc):
        """uav_fail（2026-12-04，M3 第 5 項：追到一半出事）：情境檔 {"after_s": 秒} —— 第一台拿到 track 任務（空中監看角色）的無人機，
        拿到後 after_s 秒把它的 PX4 模擬電池改成幾秒內耗盡（SIM_BAT_DRAIN 5 s、最低 5%）→ 電量 ≤ min_battery（20%）→ adapter 返航、
        手上的步驟回 E_LOW_BATTERY → 任務交回 CBBA；沒有別台能做時 optional 角色由閘道略過，狗的 wait_for 照 skip_satisfies 放行"""
        cfg = sc.get("uav_fail")
        if not cfg or plan.get("uav_fail"):
            return
        f_id = self.cfg["fields"]["task_id"]
        for e in self.run.events:
            if e["kind"] != "assigned" or not e["msg"].get(f_id) or '"track"' not in str(e["msg"].get("spec", "")):
                continue
            if time.time() - e["t"] < float(cfg.get("after_s", 15.0)):
                return
            vid = e["uav"]
            binp = "/opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-param"
            # COM_LOW_BAT_ACT 0（2026-12-09）：PX4 的低電量只警告、不自己 RTL —— 5 s 就耗盡時電量一下掉到 PX4 的危急門檻，
            # PX4 搶走 offboard、爬到 30 m 直線飛回去（穿過禁飛區）；返航交給 adapter（維持高度、繞禁飛區、降落在起降板）
            self.env.exec(self.env.sim(), f"{binp} --instance {vid} set COM_LOW_BAT_ACT 0 ; "
                                          f"{binp} --instance {vid} set SIM_BAT_MIN_PCT 5 ; "
                                          f"{binp} --instance {vid} set SIM_BAT_DRAIN 5")
            plan["uav_fail"] = dict(uav=vid, t=time.time(), task_id=int(e["msg"][f_id]))
            self.reply(f"  {time.time() - t0:5.1f} s  {self.env.name(vid)} 追蹤中出事：模擬電池耗盡 → 應該返航、交回任務")
            return

    # 影片的字幕：情境裡重要的時刻（2026-12-08，使用者：監視器任務轉換、UAV 降級的影片看不到想表達的東西）
    STORY = [   # (log 檔的 glob, 關鍵字的正規式, 中文, 英文)；{who} = 這個 log 的載具，{1}… = 正規式的群組
        ("stack_uav*.log", r"track：參考位置附近有 (\d+) 個", "{who} 看到 {1} 個人，分不出哪個是監視器的目標，先在上空等",
         "{who}: {1} people near the camera's target - waiting"),
        ("stack_uav*.log", r"track：鎖定目標", "{who} 鎖定目標，開始追蹤", "{who} locked on the target"),
        ("stack_uav*.log", r"追蹤交接：同組角色 \d+（機號 (\d+)）已看到目標", "{who} 交接給 {dog1}（已看到目標），結束追蹤",
         "{who} hands over to {dog1}"),
        ("stack_uav*.log", r"電量 [\d.]+ % ≤ [\d.]+ %：返航", "{who} 電量耗盡 → 返航，空中角色交回 CBBA",
         "{who}: battery low -> RTL, air role handed back"),
        ("stack_uav*.log", r"返航：已降落在起降點", "{who} 降落在起降板（電量不足，不再起飛）", "{who} landed on its pad (battery low)"),
        ("stack_uav*.log", r"禁飛區：直線會穿過 (\S+)，繞行", "{who} 繞過禁飛區 {1}", "{who} detours around no-fly zone {1}"),
        ("stack_uav*.log", r"禁飛區：目標 .* 在 (\S+) 裡", "{who} 的目標在禁飛區 {1} 裡，停在邊線外",
         "{who}: target inside no-fly zone {1}, holding at the edge"),
        ("dog_bt_*.log", r"WaitGate.*⏸ .*等前置條件", "{who} 到點，等無人機定位", "{who} waits for the UAV to locate the target"),
        ("dog_bt_*.log", r"WaitGate.*⏸ .*到會合點", "{who} 到會合點，等另一隻狗", "{who} at the meeting point, waiting"),
        ("dog_bt_*.log", r"WaitGate.*▶ .*可以開始了", "{who} 條件滿足，開始拍", "{who}: gate open, inspecting"),
        ("node_gcs.log", r"optional 角色 \S+ 略過（(O\d)", "閘道略過 optional 空中角色（{opt}）",
         "gateway skips the optional air role ({opt_en})"),
        ("node_events.log", r"(ev_\d+) DISPATCH (\S+)（plan 1）：注入 (\d+)", "{1} 派遣 {2}（{3} 個角色）",
         "{1} dispatched {2} ({3} roles)"),
    ]
    OPT_REASON = {"O1": ("沒有能做的無人機", "no UAV available"), "O2": ("沒人接", "nobody took it"),
                  "O3": ("必要角色都做完", "required roles done")}

    def build_story(self, plan):
        """各台 log 裡的關鍵時刻 → plan["story"]（[{t, zh, en}]，照時間）；label_gazebo.py、demo.mp4 當字幕"""
        import glob
        env = self.env
        dog_ids = sorted(d["id"] for d in plan.get("dog") or [])
        dog_name = {i: f"dog{k + 1}" for k, i in enumerate(dog_ids)}
        ns_name = {d["ns"]: dog_name[d["id"]] for d in plan.get("dog") or []}
        stamp = re.compile(r"\[(\d{9,}\.\d+)\]")
        out, seen = [], set()
        for pat, rx, zh, en in self.STORY:
            for path in sorted(glob.glob(os.path.join(self.run.out, pat))):
                base = os.path.basename(path)
                who = (f"uav{base[len('stack_uav'):-4]}" if base.startswith("stack_uav") else
                       ns_name.get(base[len("dog_bt_"):-4], base[len("dog_bt_"):-4]) if base.startswith("dog_bt_") else "")
                try:
                    lines = open(path, encoding="utf-8", errors="replace").read().splitlines()
                except OSError:
                    continue
                for line in lines:
                    m, ts = re.search(rx, line), stamp.search(line)
                    if not m or not ts:
                        continue
                    g = m.groups()
                    opt = self.OPT_REASON.get(g[0], (g[0], g[0])) if base == "node_gcs.log" and g else ("", "")
                    kw = dict(who=who, opt=opt[0], opt_en=opt[1],
                              dog1=dog_name.get(int(g[0]), f"機號 {g[0]}") if "dog1" in zh and g else "")
                    fmt = lambda tpl: re.sub(r"\{(\d)\}", lambda q: g[int(q.group(1)) - 1], tpl).format(**kw)
                    item = dict(t=float(ts.group(1)), zh=fmt(zh), en=fmt(en))
                    # 同一件事（同一台、同一句）30 s 內只記一次（等待、繞行會重複印）
                    key = item["zh"]
                    if any(k == key and abs(item["t"] - t) < 30.0 for k, t in seen):
                        continue
                    seen.add((key, item["t"]))
                    out.append(item)
        for v in plan.get("uav_absent") or []:
            out.append(dict(t=plan.get("t0", 0.0), zh=f"{env.name(v)} 缺席（停在起降板、不在機隊裡）",
                            en=f"{env.name(v)} absent (on the pad, not in the fleet)"))
        out.sort(key=lambda x: x["t"])
        plan["story"] = out
        plan["inspections"] = self.inspections(plan, ns_name)
        plan["sightings"] = self.sightings(ns_name)
        return out

    def sightings(self, ns_name):
        """誰在什麼時候看到什麼（2026-12-09，使用者：狗只在偵測時顯示視野、Agent 到入侵者的視線）：閘道收到的偵測 →
        [{who, t, x, y, label}]（who：dogN、uavN、固定監視器的 id）；同一個來源每 0.5 s 留一筆"""
        out, last = [], {}
        for d in self.gcs.detections() if getattr(self, "gcs", None) else []:
            if d.get("x") is None or not d.get("received"):
                continue
            src = d["source"]
            m = re.match(r"robot_camera:([^/]+)/", src)
            who = (ns_name.get(m.group(1)) or m.group(1)) if m else src
            if d["received"] - last.get(who, -1e9) < 0.5:
                continue
            last[who] = d["received"]
            out.append(dict(who=who, t=d["received"], x=float(d["x"]), y=float(d["y"]), label=d["label"]))
        return sorted(out, key=lambda q: q["t"])

    def inspections(self, plan, ns_name):
        """CBBA 任務的 inspect 在什麼時候、看哪裡（2026-12-09，使用者：看不出狗在拍）：[{who, t0, t1, x, y}]；
        gazebo_labeled.mp4 在這段時間畫一條從載具指向目標的線、標「拍照中」。狗看 dog_bt 的 PtzInspect（只算 cbba_ 的點，
        日常巡邏的不算），無人機看 adapter 的「步驟 N inspect：開始 → (x, y)」到成功／失敗／取消"""
        import glob
        stamp = re.compile(r"\[(\d{9,}\.\d+)\]")
        out = []
        for path in sorted(glob.glob(os.path.join(self.run.out, "dog_bt_*.log"))):
            who = ns_name.get(os.path.basename(path)[len("dog_bt_"):-4], "?")
            cur = None
            for line in open(path, encoding="utf-8", errors="replace"):
                ts = stamp.search(line)
                if not ts or "PtzInspect" not in line:
                    continue
                m = re.search(r"→ inspect\s+(\S+) 盯 \((-?[\d.]+), (-?[\d.]+)", line)
                if m:
                    cur = dict(who=who, t0=float(ts.group(1)), x=float(m.group(2)), y=float(m.group(3))) \
                        if m.group(1).startswith("cbba_") else None
                elif cur and ("✓" in line or "✗" in line):
                    out.append(dict(cur, t1=float(ts.group(1))))
                    cur = None
        for path in sorted(glob.glob(os.path.join(self.run.out, "stack_uav*.log"))):
            who = "uav" + os.path.basename(path)[len("stack_uav"):-4]
            cur = None
            for line in open(path, encoding="utf-8", errors="replace"):
                ts = stamp.search(line)
                if not ts or "inspect：" not in line or "_adapter]" not in line:
                    continue
                m = re.search(r"inspect：開始 → \((-?[\d.]+), (-?[\d.]+)\)", line)
                if m:
                    cur = dict(who=who, t0=float(ts.group(1)), x=float(m.group(1)), y=float(m.group(2)))
                elif cur and re.search(r"inspect：(成功|失敗|取消)", line):
                    out.append(dict(cur, t1=float(ts.group(1))))
                    cur = None
        return sorted(out, key=lambda q: q["t0"])

    def check_degrade(self, plan):
        """F1（2026-12-04，M3 第 5 項：UAV 缺席降級）：情境有 uav_absent／uav_fail 時，入侵事件不能因為沒有無人機卡住——
        optional 的空中角色可以略過、取消，必要角色（狗）都要做完。列出缺席的、出事的那台的回報、空中角色最後的狀態"""
        absent, fail = plan.get("uav_absent") or [], plan.get("uav_fail")
        if not absent and not fail:
            return
        rows = []
        if absent:
            rows.append(f"缺席（停在起降板、不參與 CBBA）：{', '.join(self.env.name(v) for v in absent)}")
        if fail:
            res = [e for e in self.run.events if e["kind"] == "result" and e["uav"] == fail["uav"] and
                   int(e["msg"].get(self.cfg["fields"]["task_id"]) or 0) == fail["task_id"] and e["t"] >= fail["t"]]
            # 電量掉得快時 cbba_node 先判定電量不夠、自己撤銷指派（比 adapter 低電量返航早），就沒有 task_result（2026-12-08）
            revoked = None
            try:
                for line in open(os.path.join(self.run.out, f"stack_uav{fail['uav']}.log"), encoding="utf-8", errors="replace"):
                    m = re.search(r"\[(\d{9,}\.\d+)\].*已不在路徑上（電量", line)
                    if m and float(m.group(1)) >= fail["t"]:
                        revoked = float(m.group(1)) - fail["t"]
                        break
            except OSError:
                pass
            rows.append(f"{self.env.name(fail['uav'])} 電量耗盡後回報：" +
                        (f"{'成功' if res[0]['msg'].get('success') else '失敗'}「{res[0]['msg'].get('detail', '')}」" if res
                         else f"cbba_node 先判定電量不夠、撤銷指派（耗電開始後 {revoked:.1f} s），沒有 task_result"
                         if revoked is not None else "沒有回報"))
        optional = self.optional_roles()
        ok = True
        for eid, e in sorted(self.gcs.events_now().items()):
            if e.get("event_type") != "perimeter_intrusion" or "-fb" in eid:
                continue
            roles = list(zip(e.get("roles") or [], [int(t) for t in e.get("task_ids") or []], e.get("role_states") or []))
            air = [f"{r} {s}" + ("（做完）" if t and self.role_done(t) else "") for r, t, s in roles
                   if r in optional.get(e.get("rule"), set())]
            must = [(r, t, s) for r, t, s in roles if r not in optional.get(e.get("rule"), set())]
            done = all(s == "DONE" or (t and self.role_done(t)) for r, t, s in must)
            ok = ok and done and e.get("state") in ("AWAITING_REVIEW", "RESOLVED")
            rows.append(f"{eid} {e.get('state')}：空中 {', '.join(air) or '—'}；必要角色 " +
                        ("都做完" if done else "沒做完：" + ", ".join(f"{r} {s}" for r, t, s in must
                                                                  if not (s == "DONE" or (t and self.role_done(t))))))
        self.res.add("F1", "UAV 缺席降級：沒有無人機也不卡住", "PASS" if ok else "FAIL", "；".join(rows))

    def check_air_role_end(self, plan, t0):
        """A1（2026-12-13，使用者選「甲」）：入侵範本的空中角色交接就是終點（不再接 return_to_dock）。無人機接了、而且不是
        故意讓它出事的那台（uav_fail）時，角色要由它回報成功（DONE），不能被閘道 O3 略過（node_gcs.log「略過（O3」）。
        沒有無人機接（缺席、O1／O2 略過）不檢查——那是 F1 的範圍。
        2026-12-15（使用者）：空中角色是 optional，範本沒有要它一定到場；狗先做完時 BT 照 O3 甲結束它、回報成功，這不是交接。
        說明照實寫結束方式（追蹤交接／必要角色完成）與有沒有到過任務點（水平 3 m 內）。
        只有範本規定了順序（有角色等空中角色，awaited_roles；yard 的入侵範本）才判 PASS／FAIL；沒規定的（8F 照伯宇：狗不等無人機）
        誰先看到、先到都是對的，只記錄（INFO）——不要在測試裡加範本沒有的硬性規定（使用者 12/15）"""
        fail = (plan.get("uav_fail") or {}).get("uav")
        optional = self.optional_roles()
        try:
            gcs_log = open(os.path.join(self.run.out, "node_gcs.log"), encoding="utf-8", errors="replace").read()
        except OSError:
            gcs_log = ""
        awaited = self.awaited_roles()
        rows, ok, n, n_ordered = [], True, 0, 0
        for eid, e in sorted(self.gcs.events_now().items()):
            if e.get("event_type") != "perimeter_intrusion" or "-fb" in eid:
                continue
            for r, t in zip(e.get("roles") or [], [int(x) for x in e.get("task_ids") or []]):
                if r not in optional.get(e.get("rule"), set()) or not t:
                    continue
                who = [h for h in self.role_holders(t, t0) if h.startswith("uav")]
                if not who or (fail and f"uav{fail}" in who):
                    continue
                n += 1
                hex_id = f"{(t >> 48) & 0xFFFF:04X}.{(t >> 32) & 0xFFFF:04X}.{t & 0xFFFFFFFF:08X}"
                skipped = re.search(re.escape(hex_id) + r" 略過（O3", gcs_log) is not None
                done = self.role_done(t)
                good = done and not skipped
                ordered = r in awaited.get(e.get("rule"), set())
                if ordered:
                    n_ordered += 1
                    ok = ok and good
                # 交接當下在等它的角色的狀況（2026-12-13 起「全部鎖定才交接」：uav_task_manager_node 的「追蹤交接：…」）
                hand = ""
                for v in (int(h[3:]) for h in who):
                    try:
                        for line in open(os.path.join(self.run.out, f"stack_uav{v}.log"), encoding="utf-8", errors="replace"):
                            m = re.search(r"追蹤交接：(.*?) → 可以結束 track", line)
                            if m:
                                hand = f"；交接時 {m.group(1)}"
                    except OSError:
                        pass
                near = self.air_role_reach(t, who)
                if good:
                    how = "DONE：追蹤交接後結束" if hand else "DONE：必要角色完成，任務完成（空中角色未交接）"
                else:
                    how = "被 O3 略過" if skipped else "沒有回報成功"
                order = "" if ordered else "（範本沒規定順序，狗不等無人機：只記錄）"
                rows.append(f"{eid} {r} → {' → '.join(who)}：{how}{near}{hand}{order}")
        if n == 0:
            return
        self.res.add("A1", "空中角色以 DONE 結束（不是被 O3 略過）",
                     ("PASS" if ok else "FAIL") if n_ordered else "INFO", "；".join(rows))

    def check_crash(self, plan, t0, hold_s=2.0):
        """U2（2026-12-15）：墜機。adapter 認為自己在空中（stack log 最後的「平台狀態」是 AIRBORNE）時，高度掉到巡檢高度一半以下
        持續 hold_s 秒 → FAIL。正常降落、低電量返航時平台狀態會先變 LANDED／EMERGENCY，不算。
        起因：8F 離牆 0.3 m 時無人機撞到大廳柱子翻機（20261215_140055、141743），adapter 一直是 AIRBORNE、報告全部 PASS。
        另外列出 PX4 的「Attitude failure」行數（只記錄：PX4 的 log 沒有時間）"""
        alt = float(self.cfg["uav"]["altitude"])
        try:
            evs = [json.loads(l) for l in open(os.path.join(self.run.out, "events.jsonl"), encoding="utf-8") if l.strip()]
        except (OSError, ValueError):
            return
        absent = {int(a) for a in plan.get("uav_absent") or []}
        stamp = re.compile(r"\[(\d{9,}\.\d+)\]")
        rows, ok, n = [], True, 0
        for v in sorted({e["uav"] for e in evs if e.get("kind") == "pos" and isinstance(e.get("uav"), int) and e["uav"] < 50}):
            if v in absent:
                continue
            states = []          # (牆上時間, 平台狀態)
            try:
                for line in open(os.path.join(self.run.out, f"stack_uav{v}.log"), encoding="utf-8", errors="replace"):
                    m = re.search(r"平台狀態 ([A-Z]+)", line)
                    ts = stamp.search(line)
                    if m and ts:
                        states.append((float(ts.group(1)), m.group(1)))
            except OSError:
                pass
            if not states:
                continue
            n += 1
            st_t = [x[0] for x in states]

            def state_at(t):
                i = bisect.bisect_right(st_t, t)
                return states[i - 1][1] if i else ""
            pos = [e for e in evs if e.get("kind") == "pos" and e.get("uav") == v]
            up = next((e["t"] for e in pos if e.get("z", 0.0) >= 0.8 * alt), None)
            crash, low_since = None, None
            for e in pos:
                if up is None or e["t"] < up:
                    continue
                low = e.get("z", 0.0) < 0.5 * alt and state_at(e["t"]) == "AIRBORNE"
                if low:
                    low_since = e["t"] if low_since is None else low_since
                    if e["t"] - low_since >= hold_s:
                        crash = (low_since, e["x"], e["y"], min(q.get("z", 0.0) for q in pos if q["t"] >= low_since))
                        break
                else:
                    low_since = None
            att = 0
            try:
                att = sum(1 for l in open(os.path.join(self.run.out, f"px4_{v}.log"), encoding="utf-8", errors="replace")
                          if "Attitude failure" in l)
            except OSError:
                pass
            att_txt = f"；PX4 Attitude failure {att} 行" if att else ""
            if crash:
                ok = False
                rows.append(f"uav{v} 墜機：開始後 {crash[0] - t0:.0f} s 在 ({crash[1]:.1f}, {crash[2]:.1f}) 高度掉到 "
                            f"{0.5 * alt:.1f} m 以下（最低 {crash[3]:.1f} m），adapter 還是 AIRBORNE{att_txt}")
            else:
                lowest = min((e.get("z", 0.0) for e in pos if up and e["t"] >= up and state_at(e["t"]) == "AIRBORNE"),
                             default=None)
                rows.append(f"uav{v} 沒有墜機" + (f"（在空中時最低 {lowest:.2f} m）" if lowest is not None else "") + att_txt)
        if n:
            self.res.add("U2", "沒有墜機：在空中時高度沒掉到巡檢高度一半以下", "PASS" if ok else "FAIL", "；".join(rows))

    def air_role_reach(self, task_id, who, radius=3.0):
        """空中角色的無人機有沒有到過任務點（2026-12-15）：接任務（assigned）到下一次派遣之間，水平離任務點 radius m 內。
        回傳「；到過任務點（xx s）」或「；沒到任務點（最近 xx m）」；讀不到紀錄回傳空字串"""
        try:
            evs = [json.loads(l) for l in open(os.path.join(self.run.out, "events.jsonl"), encoding="utf-8") if l.strip()]
        except (OSError, ValueError):
            return ""
        uids = {int(h[3:]) for h in who if h[3:].isdigit()}
        best, hit = None, None
        for v in uids:
            asg = [e for e in evs if e.get("kind") == "assigned" and e.get("uav") == v]
            for i, a in enumerate(asg):
                if int(a["msg"].get("task_id") or 0) != task_id:
                    continue
                end = next((b["t"] for b in asg[i + 1:] if int(b["msg"].get("task_id") or 0) != task_id), float("inf"))
                tx, ty = a["msg"]["position"]["x"], a["msg"]["position"]["y"]
                for e in evs:
                    if e.get("kind") == "pos" and e.get("uav") == v and a["t"] <= e["t"] <= end:
                        d = math.hypot(e["x"] - tx, e["y"] - ty)
                        best = d if best is None else min(best, d)
                        if hit is None and d <= radius:
                            hit = e["t"] - a["t"]
        if best is None:
            return ""
        return f"；到過任務點（接任務後 {hit:.0f} s）" if hit is not None else f"；沒到任務點（最近 {best:.1f} m）"

    def check_stations(self, plan):
        """S1（2026-12-07，任務點太近 → agent 反覆避讓、晃動）：event_manager 的站位間距——別的事件還開著的角色，同平台的站位
        隔 station_separation_m（2 m）；Planner 挪開（log「站位挪開」）、挪不開依優先級排先後（「排在它後面」「照常注入」）。
        有挪、有排就列出來；情境寫了 expect_spacing 而且什麼都沒發生 → FAIL（點沒有近到要處理，情境沒測到）"""
        path = os.path.join(self.run.out, "node_events.log")
        try:
            lines = open(path, encoding="utf-8", errors="replace").read().splitlines()
        except OSError:
            return
        rows = []
        for line in lines:
            for key in ("站位挪開", "排在它後面", "照常注入（交給搶占）", "擋住它的任務"):
                if key in line:
                    rows.append(line.split("]: ", 1)[-1][:160])
        expect = (self.scenario or {}).get("expect_spacing")
        if not rows and not expect:
            return
        self.res.add("S1", "站位間距：太近的任務 Planner 挪開、挪不開排先後", "FAIL" if expect and not rows else "PASS" if rows else "INFO",
                     "；".join(rows) or "沒有需要挪的站位")

    def check_team(self, plan, t0):
        """M1（2026-12-13，m3_close_tasks 改成「一件事要多台」）：情境的 expect_team {需求名稱: 台數}——那則需求的事件派出
        這麼多個角色，由不同的載具做完，站位（角色的任務位置）彼此 ≥ station_separation_m（2 m，規劃器錯開）"""
        expect = (self.scenario or {}).get("expect_team") or {}
        if not expect:
            return
        f_id = self.cfg["fields"]["task_id"]
        sep = 2.0
        events = list(self.gcs.events_now().values())
        rows, ok = [], True
        for name, n in expect.items():
            req = next((r for r in plan.get("requests") or [] if r["name"] == name), None)
            e = req and self.gcs.nearest_event(events, req["x"], req["y"])
            if not e:
                ok = False
                rows.append(f"{name}：沒有事件")
                continue
            tids = [int(t) for t in e.get("task_ids") or [] if int(t)]
            holders, spots, done = [], [], []
            for t in tids:
                who = self.role_holders(t, t0)
                holders.append(who[-1] if who else "")
                pos = None
                for ev in self.run.events:
                    if ev["kind"] in ("assigned", "dog_assigned") and ev["msg"].get(f_id) == t:
                        q = ev["msg"].get("position") or {}
                        if "x" in q:
                            pos = (float(q["x"]), float(q["y"]))
                spots.append(pos)
                done.append(self.role_done(t))
            gaps = [math.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(spots) for b in spots[i + 1:] if a and b]
            good = (len(tids) == n and all(holders) and len(set(holders)) == n and all(done) and
                    len(gaps) == n * (n - 1) // 2 and min(gaps) >= sep - 0.05)
            ok = ok and good
            rows.append(f"{name}（{e.get('event_type')}，{e.get('rule')}）：{len(tids)} 個角色 → " +
                        "、".join(f"{h or '沒人接'}{'✓' if d else '✗'}" for h, d in zip(holders, done)) +
                        (f"；站位最近 {min(gaps):.2f} m" if gaps else "；站位不明") + ("" if good else "【不符】"))
        self.res.add("M1", "一件事派多台：角色由不同的載具做完、站位錯開 ≥ 2 m", "PASS" if ok else "FAIL", "；".join(rows))

    def check_track_handover(self, plan):
        """T1（2026-12-02，M3 第 4 項）：無人機 track 接手的機上目標是入侵者，不是路人（bystander）。
        機上偵測的編號 = 1000 + 人的追蹤編號（onboard_person_sim.py）；從 stack_uavN.log 的「track：接手 … 機上編號 K」讀"""
        people = plan.get("intruders") or []
        if not people:
            return
        own = {1000 + int(q["track"]): q for q in people}
        rows, bad, n = [], False, 0
        for v in self.env.ids:
            path = os.path.join(self.run.out, f"stack_uav{v}.log")
            try:
                with open(path, encoding="utf-8", errors="replace") as f:
                    lines = f.readlines()
            except OSError:
                continue
            for line in lines:
                m = re.search(r"track：接手( \S+)?：機上相機的 \S+（機上編號 (\d+)）離參考位置 ([\d.]+) m", line)
                if m:
                    n += 1
                    q = own.get(int(m.group(2)))
                    who = (("路人 " if q.get("bystander") else "入侵者 ") + q["name"]) if q else f"機上編號 {m.group(2)}"
                    bad = bad or bool(q and q.get("bystander"))
                    rows.append(f"uav{v} 接手{m.group(1) or ''} → {who}（離參考位置 {m.group(3)} m）")
                if "分不出哪個是監視器的目標" in line:
                    rows.append(f"uav{v} 參考位置附近有多個人、先不跟")
        if n == 0:
            self.res.add("T1", "track 接手：無人機跟的是監視器的目標", "INFO", "；".join(rows) or "沒有無人機接手（沒有 track 或沒看到人）")
            return
        self.res.add("T1", "track 接手：無人機跟的是監視器的目標", "FAIL" if bad else "PASS", "；".join(rows))

    def uav_routes(self, plan, items):
        """每台無人機現在的航線（目前位置 → 手上的任務或人工指派的點；沒有目的地時只有目前位置）"""
        by_id = {p["task_id"]: (p["x"], p["y"]) for p in plan["patrol"]}
        manual = {i.get("uav"): (i["x"], i["y"]) for i in items
                  if i["kind"] == "manual" and i.get("done") and i.get("x") is not None and not self.manual_finished(i)}
        out = []
        for v in self.env.ids:
            if v not in self.run.positions:
                continue
            here = self.run.positions[v][:2]
            goal = manual.get(v) or by_id.get(self.run.assigned.get(v, (0,))[0])
            out.append((here, goal or here))
        return out

    # ------------------------------------------------------------------ 情境檔的人工指派（2026-10-20）
    def busy_uavs(self, plan):
        """正在做固定任務（plan 的巡檢任務、還沒完成）的無人機 → {uav: 點名}"""
        f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
        done = {e["msg"].get(f_id) for e in self.run.events if e["kind"] == "result" and e["msg"].get(f_ok) is True}
        out = {}
        for p in plan["patrol"]:
            if p["task_id"] in done:
                continue
            for v in self.run.holders(p["task_id"]):
                if v in self.run.positions:
                    out[v] = p["point"]
        if getattr(self, "routine", None):   # 例行巡邏中的也算在忙（2026-11-26：G1～G3 改成例行巡邏）
            manual = {m.get("target") for m in plan.get("manual") or [] if isinstance(m, dict) and m.get("ok")
                      and not m.get("clear") and self.manual_done_t(m) is None}
            for v in self.env.ids:
                if v in self.run.positions and v not in out and f"uav{v}" not in manual:
                    out[v] = "patrol"
        return out

    def placement_spot(self, kind):
        """照 demo.placement[kind]（沒有時用 placement.default）的比例抽一個候選點（2026-11-05）：kind = "fire" 或 "task"。
        回傳 (x, y, info)；info = dict(where = beside／top／open, equip = 設備名稱, z = 火的高度（設備頂上時是頂面）)。
        beside：隨機一個設備，外緣往外 beside_gap m；top：設備頂面往內縮 0.6 m（tag 1 m 見方要整個貼得上去）；
        open：範圍內隨機、離每個設備 ≥ open_clear m（和「設備旁」分得開）"""
        pl = self.cfg["demo"].get("placement", {})
        weights = pl.get(kind) or pl.get("default") or {"open": 1.0}
        cats = [c for c in ("beside", "top", "open") if weights.get(c, 0) > 0 and (c == "open" or self.equip)]
        cat = self.rng.choices(cats, weights=[weights[c] for c in cats])[0]
        x0, x1, y0, y1 = self.area
        if cat == "open":
            clear = pl.get("open_clear", 2.0)
            for _ in range(200):
                x, y = self.rng.uniform(x0, x1), self.rng.uniform(y0, y1)
                if not any(in_footprint(e, x, y, clear) for e in self.equip):
                    return round(x, 1), round(y, 1), dict(where="open", equip="", z=0.0)
            return None
        e = self.rng.choice(self.equip)
        if cat == "top":
            if "r" in e:
                a, r = self.rng.uniform(0, 2 * math.pi), (max(0.0, e["r"] - 0.8)) * math.sqrt(self.rng.random())
                x, y = e["x"] + r * math.cos(a), e["y"] + r * math.sin(a)
            else:
                x = e["x"] + self.rng.uniform(-1, 1) * max(0.0, e["hx"] - 0.6)
                y = e["y"] + self.rng.uniform(-1, 1) * max(0.0, e["hy"] - 0.6)
            return round(x, 1), round(y, 1), dict(where="top", equip=e["name"], z=round(e["top"], 2))   # 標記、火點的高度
        g = self.rng.uniform(*pl.get("beside_gap", [0.5, 2.0]))
        if "r" in e:
            a = self.rng.uniform(0, 2 * math.pi)
            x, y = e["x"] + (e["r"] + g) * math.cos(a), e["y"] + (e["r"] + g) * math.sin(a)
        else:   # 隨機一邊，沿著那一邊均勻
            side = self.rng.randrange(4)
            t = self.rng.uniform(-1, 1)
            if side < 2:
                x, y = e["x"] + (1 if side == 0 else -1) * (e["hx"] + g), e["y"] + t * (e["hy"] + g)
            else:
                x, y = e["x"] + t * (e["hx"] + g), e["y"] + (1 if side == 2 else -1) * (e["hy"] + g)
        return round(x, 1), round(y, 1), dict(where="beside", equip=e["name"], z=0.0)

    def where_text(self, x, y):
        """挑點時記下的類別 → 「TB3 旁」「tank_1 頂上」「空地」；不是 placement 挑的點回傳空字串"""
        info = self.spot_info.get((x, y))
        if not info:
            return ""
        return {"beside": f"{info['equip']} 旁", "top": f"{info['equip']} 頂上", "open": "空地"}[info["where"]]

    def random_spot(self, plan, items, min_from_uavs=0.0, near=None, keep_away=(), kind="task", avoid_routes=(),
                    fire_gap=True, exempt=None):
        """範圍內隨機一點：離場景的點、已插入的任務／火點、起飛點都 ≥ min_gap，離每台現在的位置 ≥ min_from_uavs，
        離 keep_away 的點 ≥ view_keep（下視相機看得到的範圍：火不要被別台順路看到）、不在障礙物範圍（demo.keep_out）內。
        near = (x, y, r1, r2)：改成在那一點周圍 r1～r2 m 內隨機。找不到回傳 None"""
        x0, x1, y0, y1 = self.area
        use_placement = near is None and (self.equip or self.cfg["demo"].get("placement"))
        taken = [(p["x"], p["y"]) for p in plan["points"].values()] + [(p["x"], p["y"]) for p in plan["patrol"]] + \
            [(f["x"], f["y"]) for f in plan["fires"] if "x" in f] + [self.env.home(v) for v in self.env.ids] + \
            [(it["x"], it["y"]) for it in items if it.get("x") is not None and it.get("done")]
        uavs = [self.run.positions[v][:2] for v in self.env.ids if v in self.run.positions]
        # 火 ↔ 任務點保持 fire_gap（2026-11-05）：挑火時避開所有任務點，挑任務點時避開所有火；M 和 M 的火不檢查
        # （fire_gap=False，照原本的做法）
        task_pts = [(p["x"], p["y"]) for p in plan["patrol"]] + \
            [(m["x"], m["y"]) for m in (plan.get("manual") or []) if not m.get("clear")] + \
            [(i["x"], i["y"]) for i in items if i.get("x") is not None and i["kind"] in ("task", "manual")]
        fire_pts = [(f["x"], f["y"]) for f in plan["fires"] if "x" in f]
        apart = (task_pts if kind == "fire" else fire_pts) if fire_gap else []   # M 的火不檢查（照原本的做法）
        if exempt is not None:      # 那個任務自己不算
            apart = [q for q in apart if math.hypot(q[0] - exempt[0], q[1] - exempt[1]) > 0.05]
        # 火只放在有人會經過的範圍（2026-11-05，demo.fire_in_coverage）：狗的巡檢線 dog_detect.radius 內、
        # 或無人機現在航線的下視相機範圍內。M 的火（fire_gap=False）照原本的位置規則，不檢查
        coverage = []
        if kind == "fire" and fire_gap and near is None and self.cfg["demo"].get("fire_in_coverage"):
            r_dog = (self.cfg["demo"].get("dog_detect") or {}).get("radius", 0.0)
            coverage = [(a, b, r_dog) for a, b in self.dog_patrol_segments] if r_dog > 0 else []
            coverage += [(a, b, self.view_keep) for a, b in self.uav_routes(plan, items) if a != b]
            # 無人機的例行巡邏（2026-11-27）：G1 → G2 → G3 → G1 的環一直有人飛；固定監視器的範圍也算
            for r in (plan.get("routine_routes") or {}).values():
                ring = [(q["x"], q["y"]) for q in r]
                coverage += [(a, b, self.view_keep) for a, b in zip(ring, ring[1:] + ring[:1]) if len(ring) > 1]
            coverage += [((c["x"], c["y"]), (c["x"], c["y"]), c["radius"]) for c in self.cfg["demo"].get("fixed_cameras") or []]
        for _ in range(1000):
            info = None
            if near:
                a, r = self.rng.uniform(0, 2 * math.pi), self.rng.uniform(near[2], near[3])
                x, y = round(near[0] + r * math.cos(a), 1), round(near[1] + r * math.sin(a), 1)
                gap = 1.0     # 火在 M 旁：只要不疊在別的點上
            elif use_placement:
                got = self.placement_spot(kind)
                if got is None:
                    continue
                x, y, info = got
                gap = self.min_gap
            else:
                x, y = round(self.rng.uniform(x0, x1), 1), round(self.rng.uniform(y0, y1), 1)
                gap = self.min_gap
            on_top = info is not None and info["where"] == "top"
            if not (x0 <= x <= x1 and y0 <= y <= y1) or (self.blocked(x, y) and not on_top) or \
                    any(in_footprint(c, x, y, 0.5) for c in self.covers):
                continue
            if kind != "fire" and self.nofly(x, y):   # 無人機的任務點不放在禁飛區（閘道會拒收，2026-12-10）
                continue
            if all(math.hypot(x - a, y - b) >= gap for a, b in taken) and \
                    all(math.hypot(x - a, y - b) >= min_from_uavs for a, b in uavs) and \
                    all(math.hypot(x - a, y - b) >= self.view_keep for a, b in keep_away) and \
                    all(seg_dist(x, y, a, b) >= self.view_keep for a, b in avoid_routes) and \
                    all(math.hypot(x - a, y - b) >= self.fire_gap for a, b in apart) and \
                    (not coverage or any(seg_dist(x, y, a, b) <= r for a, b, r in coverage)):
                if info:
                    self.spot_info[(x, y)] = info
                return x, y
        return None

    def fleet_override(self, caps):
        """情境的 fleet_caps（2026-12-10，s4：狗各有專長）：{"機號": [加的能力]}。複製 registry/ 到這一輪的輸出目錄、
        fleet.yaml 加上這些能力，閘道、event_manager、各台的 cbba_node 都讀這一份（env.reg）；正式的 registry/fleet.yaml 不動。
        狗的 adapter 也照能力開 inspect 的模式（thermal_camera → thermal、zoom → zoom，DOG_INSPECT_MODES）"""
        self.inspect_modes = {}
        self.env.registry_dir = None
        if not caps:
            return
        src = os.path.join(self.env.host_repo, "registry")
        dst = os.path.join(self.run.out, "registry")
        shutil.copytree(src, dst, dirs_exist_ok=True)
        path = os.path.join(dst, "fleet.yaml")
        doc = yaml.safe_load(open(path, encoding="utf-8"))
        for r in doc.get("robots", []):
            extra = [c for c in caps.get(str(r["id"]), []) if c not in r["capabilities"]]
            r["capabilities"] = r["capabilities"] + extra
            if r.get("platform") == "quadruped":
                self.inspect_modes[int(r["id"])] = ["rgb"] + [m for c, m in (("thermal_camera", "thermal"), ("zoom", "zoom"))
                                                              if c in r["capabilities"]]
        with open(path, "w", encoding="utf-8") as fh:
            fh.write("# itest 這一輪的機隊（情境的 fleet_caps 加了能力，2026-12-10）；正式的在 registry/fleet.yaml\n")
            yaml.safe_dump(doc, fh, allow_unicode=True, sort_keys=False)
        self.env.registry_dir = self.env.to_container(dst)
        print("  機隊能力（情境的 fleet_caps）：" + "；".join(f"{k} 加 {', '.join(v)}" for k, v in caps.items()))

    def nofly(self, x, y):
        """(x, y) 在無人機的禁飛區裡（site-config/<world>/zones.geojson 的 no_entry 含 uav）。2026-12-10：情境產生器是禁飛區
        （12/08）之前寫的，20261210_104426_demo 的 T1 放進 Z_NOFLY_TB12，閘道拒收（ZONE_FORBIDDEN）→ D1 FAIL；
        無人機的任務點（T、M，和 M 旁的火）挑點時就避開。隨機的火不限制（狗、固定監視器也看得到）"""
        if not hasattr(self, "_uav_zones"):
            self._uav_zones = load_zones(os.path.join(self.env.host_repo, "site-config", self.cfg["demo"]["world"], "zones.geojson"))
        return forbidden_zone(self._uav_zones, x, y, 1) is not None

    def blocked(self, x, y):
        """(x, y) 不能放點：有 demo.equipment 時是設備本體（往外 0.3 m）或遮蔽物（鋼構棚頂）底下（2026-11-05：使用者
        「點不在設備本體裡面、不在鋼構棚底下」）；沒有時照舊看 config 的 demo.keep_out（[x0, x1, y0, y1]）"""
        if self.equip:
            return any(in_footprint(e, x, y, 0.3) for e in self.equip) or \
                any(in_footprint(c, x, y, 0.5) for c in self.covers)
        return any(a <= x <= b and c <= y <= d for a, b, c, d in self.cfg["demo"].get("keep_out", []))

    def manual_now(self, it, plan, t0, items):
        """情境檔的人工指派 M（2026-10-20，使用者的新測試流程 2-2）：
        a. target "busy"：從正在做固定任務（G）的無人機隨機挑一台；M 的位置隨機（離每台 ≥ 8 m，要飛一段）→ 那台交還 G、去 M
        b. fire：同時在那台飛往 M 的路上（線段 route 比例處）或 M 旁（near m 內）隨機起火，離其他無人機、其他任務點 ≥ 6.5 m，
           只有它會看到（≥ view_keep）→ 照火警 BT 發布地面任務、監控到狗處理完，M 延遲（BT 印「人工指派 … 延遲」）"""
        env, d = self.env, self.cfg["demo"]
        now = time.time()
        busy = self.busy_uavs(plan)
        if it["target"] == "busy" and not busy:
            it.pop("ready_t", None)      # 等的時候 G 都做完了：等下一台開始做 G
            return
        if it["target"] == "busy":
            v = self.rng.choice(sorted(busy))
        else:
            v = int(str(it["target"]).replace("uav", ""))
        if v not in self.run.positions:
            return
        px, py = self.run.positions[v][:2]
        others = [self.run.positions[u][:2] for u in env.ids if u != v and u in self.run.positions]
        open_pts = [(p["x"], p["y"]) for p in plan["patrol"] if p["point"] != busy.get(v)]
        if it["x"] is None:
            xy = None
            for _ in range(50):
                xy = self.random_spot(plan, items, min_from_uavs=7.0, fire_gap=False)
                if xy and math.hypot(xy[0] - px, xy[1] - py) >= 8.0:
                    break
                xy = None
            if xy is None:
                return      # 下一輪再試
            it["x"], it["y"] = xy
        mx, my = it["x"], it["y"]
        fire = None
        fc = it.get("fire")
        if fc:
            route = fc.get("route", [0.4, 0.8])
            near = fc.get("near", 3.0)
            keep = others + open_pts + [env.home(u) for u in env.ids]
            # M 的火照原本的做法（2026-11-05 使用者）：放在 M 的路上或 M 旁，不檢查和任務點的距離 fire_gap
            # （同一台先處理火、再做 M；fire_gap 只用在隨機插入的任務 T 和火之間）
            use_route = self.rng.random() < fc.get("route_prob", 0.5) and math.hypot(mx - px, my - py) >= 8.0
            if use_route:
                L = math.hypot(mx - px, my - py)
                for _ in range(100):
                    k, off = self.rng.uniform(*route), self.rng.uniform(-0.5, 0.5)
                    fx = round(px + (mx - px) * k - (my - py) / L * off, 2)
                    fy = round(py + (my - py) * k + (mx - px) / L * off, 2)
                    if not self.blocked(fx, fy) and all(math.hypot(fx - a, fy - b) >= self.view_keep for a, b in keep):
                        fire = (fx, fy, f"uav{v} 往 {it['name']} 的路上（{k:.0%}）")
                        break
            if fire is None:
                xy = self.random_spot(plan, items, near=(mx, my, 1.5, near), keep_away=keep, fire_gap=False)
                if xy:
                    fire = (xy[0], xy[1], f"{it['name']} 旁 {math.hypot(xy[0] - mx, xy[1] - my):.1f} m")
        it["done"] = True
        it["uav"], it["from"], it["t"] = v, busy.get(v), now
        held = self.run.assigned.get(v, (0, 0, 0))[0]
        it["held"] = held
        if v in busy:
            self.reply(f"  {now - t0:5.1f} s  uav{v} 原本在做 {busy[v]}，人工指派後交還")
        self.manual_cmd([f"uav{v}", str(mx), str(my)], it["duration"], plan, t0, {})
        label = plan["manual"][-1]["label"] if plan.get("manual") else it["name"]
        it["label"] = label
        mz = (self.spot_info.get((mx, my)) or {}).get("z", 0.0)
        env.exec(env.sim(), f"patrol_scenario.sh mark-at {mx} {my} {label} M {mz:g}", env={"CBBA_SCENARIO": d["world"]})
        it["n"] = self.n_manual
        if plan.get("manual"):
            plan["manual"][-1].update(name=it["name"], held=held, held_point=busy.get(v), where=self.where_text(mx, my),
                                      z=mz)
            if not plan["manual"][-1]["ok"]:
                it["finished"] = True      # 被拒絕：不用等它做完（M1 會標 FAIL）
        if fire:
            fx, fy, where = fire
            fname = f"F_{it['name']}"
            env.exec(env.sim(), f"patrol_scenario.sh fire-at {fx} {fy} {fname}", env={"CBBA_SCENARIO": d["world"]})
            plan["fires"].append(dict(name=fname, x=fx, y=fy, custom=True, spawned=time.time(), manual=it["name"],
                                      where=where))
            it["fire_xy"] = (fx, fy)
            self.reply(f"  {time.time() - t0:5.1f} s  起火 {fname} ({fx:g}, {fy:g})：{where}")
        elif fc:
            self.reply(f"  找不到放火的位置（離其他無人機、任務點都 ≥ {self.view_keep:.1f} m），這次 M 沒有火")

    def manual_pair_now(self, it, plan, t0, items):
        """對調（2026-10-24，使用者：要看到航線交叉時的避碰）：兩台用人工指派互相飛到對方「現在」的位置，一定正面交會。
        pair：["uav1", "uav3"]，或 "auto" = 當下距離最遠、不在人工指派中的兩台；兩台要相距 ≥ min_dist（預設 15 m），
        否則等下一輪；等超過 wait 秒（預設 30 s）就略過這次（2026-10-24：排在大家都做完、回到起降板之後，最遠只有 4 m，
        一直等到時限，看起來像卡住）。被指派的那台手上有 CBBA 任務時照人工指派的規則交還（PREEMPTED_BY_MANUAL）"""
        env = self.env

        def give_up(why):
            if time.time() - it.get("ready_t", time.time()) < it["wait"]:
                return
            it.update(done=True, finished=True, skipped=why)
            self.reply(f"  {time.time() - t0:5.1f} s  對調 {it['name']} 略過：{why}（等了 {it['wait']:g} s）")
        # 只挑停著的（水平速度 < 0.3 m/s）：指派要 3～4 s 才送到，飛行中的這段時間會跑掉 10 m 以上，兩條航線就不交會了
        # （2026-10-24 SITL：記下位置 4 s 後才出發，最近 20 m，看不到 CBF）
        pos = {v: self.run.positions[v][:2] for v in env.ids
               if v in self.run.positions and self.uav_speed(v) < 0.3}
        in_manual = set()
        for i in items:
            if i["kind"] == "manual" and i.get("done") and not self.manual_finished(i):
                in_manual |= {i.get("uav"), i.get("uav_b")}
        if it["pair"] == "auto":
            free = sorted(v for v in pos if v not in in_manual)
            pairs = [(math.hypot(pos[a][0] - pos[b][0], pos[a][1] - pos[b][1]), a, b)
                     for k, a in enumerate(free) for b in free[k + 1:]]
            if not pairs:
                give_up("沒有兩台停著、不在人工指派中的無人機")
                return
            d, a, b = max(pairs)
        else:
            a, b = (int(str(x).replace("uav", "")) for x in it["pair"])
            if a not in pos or b not in pos or a in in_manual or b in in_manual:
                give_up(f"uav{a}、uav{b} 沒有位置或在人工指派中")
                return
            d = math.hypot(pos[a][0] - pos[b][0], pos[a][1] - pos[b][1])
        if d < it["min_dist"]:
            give_up(f"最遠的兩台只相距 {d:.1f} m（< {it['min_dist']:g} m）")
            return
        (ax, ay), (bx, by) = pos[a], pos[b]
        now = time.time()
        it.update(done=True, uav=a, uav_b=b, t=now, x=round(bx, 1), y=round(by, 1), xb=round(ax, 1), yb=round(ay, 1),
                  dist=d)
        jobs = [self.manual_prepare([f"uav{a}", str(it["x"]), str(it["y"])], it["duration"], plan, {}),
                self.manual_prepare([f"uav{b}", str(it["xb"]), str(it["yb"])], it["duration"], plan, {})]
        self.reply(f"  {now - t0:5.1f} s  對調 {it['name']}：uav{a} ↔ uav{b}（{jobs[0]['label']}、{jobs[1]['label']}，"
                   f"相距 {d:.1f} m，互相飛到對方的位置、同時出發，正面交會）")
        # 兩個指派同時送（一台一台送時第二台晚 3～4 s 出發，航線就錯開了）
        threads = [threading.Thread(target=self.manual_send, args=(j,)) for j in jobs]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        for j, key in zip(jobs, ("n", "n_b")):
            self.manual_record(j, plan, t0)
            it[key] = j["n"]
            plan["manual"][-1].update(name=j["label"], pair=it["name"])
            env.exec(env.sim(), f"patrol_scenario.sh mark-at {j['x']} {j['y']} {j['label']}",
                     env={"CBBA_SCENARIO": self.cfg["demo"]["world"]})

    def behind_spot(self, it, plan, items):
        """「behind": "manual"（2026-10-24，使用者：找會讓路徑交叉的任務點，不用對調）：任務放在「正在人工指派點懸停」的
        那台 H 後方——閒著的 I 往 H 的延長線上、H 後方 6～10 m（左右偏 0～1 m）。CBBA 的出價看距離，兩台在飛行中交叉的
        分配幾乎不會出現（交叉的話對調一定更近），所以改成讓 I 的航線經過不會讓開的 H（人工指派中、不參與 CBBA，不會把任務
        搶走；任務懸停、路權比較高）→ I 要用 VO 繞過 H。條件：I 到 T 的距離 < 0.8 × 其他每一台（閒著的用目前位置；正在做任務的
        用它目前任務點的位置——CBBA 會把新任務排在它手上的任務後面，2026-10-24 SITL：只比閒著的，T1 被做 G2 的 uav1 接走、
        沒經過 H），在範圍內、不在障礙物裡、離其他任務點和火 ≥ min_gap。回傳 (x, y)，記下 it["via"] = (H, I)；找不到回傳 None"""
        pos = {v: self.run.positions[v][:2] for v in self.env.ids if v in self.run.positions}
        hovering = [i.get("uav") for i in items if i["kind"] == "manual" and i.get("done") and not i.get("pair")
                    and not self.manual_finished(i)]
        hovering = [v for v in hovering if v in pos and self.uav_speed(v) < 0.3]
        busy_manual = set(hovering) | {i.get("uav") for i in items if i["kind"] == "manual" and i.get("done")
                                       and not self.manual_finished(i)}
        idle = [v for v in pos if v not in busy_manual and self.run.assigned.get(v, (0,))[0] in (0, None)]
        # 其他可能接 T 的：不在人工指派中的每一台；正在做任務的用任務點的位置（CBBA 從那裡算新任務的距離）
        task_xy = {p["task_id"]: (p["x"], p["y"]) for p in plan["patrol"]}
        start = {}
        for v in pos:
            if v in busy_manual:
                continue
            tid = self.run.assigned.get(v, (0,))[0]
            start[v] = task_xy.get(tid, pos[v]) if tid not in (0, None) else pos[v]
        x0, x1, y0, y1 = self.area
        taken = [(p["x"], p["y"]) for p in plan["patrol"]] + [(f["x"], f["y"]) for f in plan["fires"] if "x" in f]
        for h in hovering:
            for i in sorted(idle, key=lambda v: -math.hypot(pos[v][0] - pos[h][0], pos[v][1] - pos[h][1])):
                hx, hy = pos[h]
                ix, iy = pos[i]
                L = math.hypot(hx - ix, hy - iy)
                if L < 8.0:
                    continue                    # 太近：I 一出發就在 H 旁邊，看不出繞行
                ux, uy = (hx - ix) / L, (hy - iy) / L
                for dist in (8.0, 6.0, 10.0):
                    for lat in (0.0, 0.5, -0.5, 1.0, -1.0):
                        x, y = round(hx + ux * dist - uy * lat, 1), round(hy + uy * dist + ux * lat, 1)
                        if not (x0 <= x <= x1 and y0 <= y <= y1) or self.blocked(x, y) or self.nofly(x, y):
                            continue
                        if any(math.hypot(x - a, y - b) < self.min_gap for a, b in taken):
                            continue
                        di = math.hypot(x - ix, y - iy)
                        if any(math.hypot(x - start[j][0], y - start[j][1]) * 0.8 <= di for j in start if j != i):
                            continue            # 別台（閒著的或做完手上任務後）比較近，CBBA 會給它
                        it["via"] = (h, i)
                        return x, y
        return None

    def uav_speed(self, v):
        """uav v 最近的水平速度（events 裡最後兩筆位置）"""
        last = []
        for e in reversed(self.run.events):
            if e["kind"] == "pos" and e["uav"] == v:
                last.append(e)
                if len(last) == 2:
                    break
        if len(last) < 2 or last[0]["t"] - last[1]["t"] <= 0:
            return math.inf
        return math.hypot(last[0]["x"] - last[1]["x"], last[0]["y"] - last[1]["y"]) / (last[0]["t"] - last[1]["t"])

    def pair_report(self, it, t0):
        """對調的紀錄：兩台之間的最近距離（events 的位置）、BT 記到的避碰（誰讓、往哪邊）"""
        a, b = it["uav"], it["uav_b"]
        track = {a: [], b: []}
        for e in self.run.events:
            if e["kind"] == "pos" and e["uav"] in track and e["t"] >= it["t"]:
                track[e["uav"]].append((e["t"], e["x"], e["y"]))
        best = None
        j = 0
        tb = track[b]
        for t, x, y in track[a]:
            while j + 1 < len(tb) and abs(tb[j + 1][0] - t) <= abs(tb[j][0] - t):
                j += 1
            if tb and abs(tb[j][0] - t) <= 0.3:
                d = math.hypot(x - tb[j][1], y - tb[j][2])
                if best is None or d < best[0]:
                    best = (d, t)
        notes = []
        for v in (a, b):
            path = os.path.join(self.run.out, f"stack_uav{v}.log")
            if not os.path.exists(path):
                continue
            for line in open(path, encoding="utf-8", errors="replace"):
                m = re.search(r"\[(\d+\.\d+)\] \[[^\]]+\]: (避碰：(預測|和).*|警告：避碰.*)", line)
                if m and float(m.group(1)) >= it["t"] and (f"uav{b if v == a else a}" in m.group(2) or "警告" in m.group(2)):
                    notes.append(f"uav{v} {float(m.group(1)) - t0:.1f} s {m.group(2)}")
        return best, notes

    def manual_log(self, v):
        """uav v 的 BT log 裡跟人工指派有關的行：[(牆上時間, 內容)]"""
        out = []
        path = os.path.join(self.run.out, f"stack_uav{v}.log")
        if not os.path.exists(path):
            return out
        for line in open(path, encoding="utf-8", errors="replace"):
            if "人工指派" not in line and "平板任務" not in line and "地面站" not in line:
                continue
            m = re.search(r"\[(\d+\.\d+)\] \[[^\]]+\]: (.*)", line)
            if m:
                out.append((float(m.group(1)), m.group(2).strip()))
        return out

    def manual_finished(self, it):
        """M 做完了沒（BT 的「平板任務 N 完成」）；log 每 2 s 才讀一次"""
        if it.get("finished"):
            return True
        if not it.get("done") or "n" not in it:
            return False
        if time.time() - it.get("checked", 0.0) >= 2.0:
            it["checked"] = time.time()
            jobs = [(it["uav"], it["n"])] + ([(it["uav_b"], it["n_b"])] if it.get("pair") and "n_b" in it else [])
            it["finished"] = all(any(f"平板任務 {n} 完成" in text for _, text in self.manual_log(v)) for v, n in jobs)
        return bool(it.get("finished"))

    def ground_station_watch(self, plan, t0):
        """地面站／平板的即時通知（2026-10-20 使用者：人工指派延遲、交還這些現象要在 terminal 警告使用者，不是錯誤）：
        - 被人工指派的無人機的 BT log（stack_uavN.log）裡「人工指派／地面站／平板任務」的行（延遲、繼續、完成）
        - task_result 的 PREEMPTED_BY_MANUAL（交還 CBBA 任務）→ 之後別台拿到那個任務時印「改由 uavK 接手」
        --interactive 時也寫給 insert.py 的 terminal。每 0.5 s 看一次"""
        now = time.time()
        if now - getattr(self, "_gs_t", 0.0) < 0.5:
            return
        self._gs_t = now
        off = self.__dict__.setdefault("_gs_off", {})
        handover = self.__dict__.setdefault("_gs_handover", {})    # task_id → 交還的那台
        names = {p["task_id"]: p["point"] for p in plan["patrol"]}
        f_id = self.cfg["fields"]["task_id"]
        events = self.run.events
        for e in events[self.__dict__.get("_gs_ev", 0):]:
            tid = e.get("msg", {}).get(f_id) if isinstance(e.get("msg"), dict) else None
            if e["kind"] == "result" and "PREEMPTED_BY_MANUAL" in (e["msg"].get("detail") or ""):
                handover[tid] = e["uav"]
                self.reply(f"  ⚠ {e['t'] - t0:5.1f} s  地面站通知：uav{e['uav']} 被人工指派，交還 "
                           f"{names.get(tid, f'{tid:08X}')}，重新競標")
            elif e["kind"] == "assigned" and tid in handover and e["uav"] != handover[tid]:
                self.reply(f"  ℹ {e['t'] - t0:5.1f} s  地面站通知：{names.get(tid, f'{tid:08X}')} 改由 uav{e['uav']} 接手")
                del handover[tid]
        self._gs_ev = len(events)
        for v in sorted({int(m["target"][3:]) for m in plan.get("manual", [])
                         if m.get("ok") and str(m.get("target", "")).startswith("uav")}):
            path = os.path.join(self.run.out, f"stack_uav{v}.log")
            if not os.path.exists(path):
                continue
            with open(path, encoding="utf-8", errors="replace") as f:
                f.seek(off.get(v, 0))
                lines = f.readlines()
                off[v] = f.tell()
            for line in lines:
                if ("人工指派" not in line and "平板任務" not in line and "地面站" not in line) or "交還 CBBA" in line:
                    continue      # 交還由上面的 task_result 印
                m = re.search(r"\[(\d+\.\d+)\] \[[^\]]+\]: (.*)", line)
                if not m:
                    continue
                text = m.group(2).strip()
                mark = "⚠" if text.startswith("警告") else "ℹ"
                self.reply(f"  {mark} {float(m.group(1)) - t0:5.1f} s  地面站通知 uav{v}：{text}")

    def manual_done_t(self, m):
        """人工指派 m（plan["manual"] 的一筆）做完的時刻（牆上時間）；還沒做完、被拒絕、解除 → None。
        無人機：BT log「平板任務 N 完成」；狗（2026-11-07）：robot_state 的 mode 在指派後變成 MANUAL、又回到 AUTO
        （假狗、伯宇的 BT 都是做完自動解除接管）"""
        label, target = str(m.get("label", "")), str(m.get("target", ""))
        if m.get("clear") or not m.get("ok") or not label[1:].isdigit():
            return None
        if target.startswith("uav"):
            return next((t for t, x in self.manual_log(int(target[3:]))
                         if f"平板任務 {label[1:]} 完成" in x and t >= m["t"]), None)
        if target.startswith("dog") and target[3:].isdigit():
            dog_id, manual_seen = int(target[3:]), False
            for e in self.run.events:
                if e["kind"] != "dog" or e.get("dog") != dog_id or e["t"] < m["t"] or "mode" not in e:
                    continue
                if e["mode"] == 1:
                    manual_seen = True
                elif e["mode"] == 0 and manual_seen:
                    return e["t"]
        return None

    def marker_watch(self, plan, t0, force=False):
        """任務做完時刪掉 Gazebo 的標記（2026-11-07 使用者：做完的任務在 Gazebo 上消失；2D 動畫的旗子變淺灰）：
        - G、T：task_result 成功 → G 刪場景的 pad_<點>、tag_<點>；T 刪 task_<名稱>
        - M（人工指派）：manual_done_t（無人機看 BT log、狗看 mode 回到 AUTO）→ task_<M 編號>
        - 火：3 m 內的地面任務 task_closed（status DONE）→ fire_<名稱>、tag_fire_<名稱>
        gazebo_labeled.mp4 的標籤照舊變灰、打勾（label_gazebo.py）。每 1 s 看一次"""
        now = time.time()
        if not force and now - getattr(self, "_mk_t", 0.0) < 1.0:
            return
        self._mk_t = now
        gone = self.__dict__.setdefault("_mk_gone", set())
        f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
        ev = self.run.events
        ok_ids = {e["msg"].get(f_id) for e in ev if e["kind"] == "result" and e["msg"].get(f_ok) is True and e["t"] >= t0}
        closed_xy = []
        ground = {e["msg"].get(f_id): e["msg"]["position"] for e in self.ground_tasks(t0)}
        for e in ev:
            if e["kind"] == "closed" and e["msg"].get("status") == 1 and e["msg"].get(f_id) in ground:
                p = ground[e["msg"][f_id]]
                closed_xy.append((p["x"], p["y"]))
        remove = []
        for p in plan["patrol"]:
            key = ("task", p["task_id"])
            if key in gone or p["task_id"] not in ok_ids:
                continue
            gone.add(key)
            remove += [f"task_{p['point']}"] if p.get("kind") == "T" else [f"pad_{p['point']}", f"tag_{p['point']}"]
        for m in plan.get("manual") or []:
            key = ("manual", str(m.get("label", "")))
            if key in gone or self.manual_done_t(m) is None:
                continue
            gone.add(key)
            remove.append(f"task_{m['label']}")
        for f in plan["fires"]:
            key = ("fire", f["name"])
            if key in gone or not f.get("spawned") or "x" not in f:
                continue
            # 事件處理完（handled，2026-11-30）：新流程的地面任務在規劃器的站位、離火超過 3 m，原本的比對對不上、火一直在
            if f.get("handled") or any(math.hypot(f["x"] - x, f["y"] - y) <= 3.0 for x, y in closed_xy):
                gone.add(key)
                remove += [f"fire_{f['name']}", f"tag_fire_{f['name']}"]
        for r in plan.get("requests") or []:
            key = ("request", r["name"])
            if key not in gone and r.get("resolved_t"):
                gone.add(key)
                remove.append(f"task_{r['name']}")
        # 狗的日常巡檢點（2026-11-07 使用者）：做完（雲台檢查完、往下一點走）刪掉，下一圈狗再出發去它時重新生成；
        # 判斷照狗 BT 的 log（dog_patrol.py，和 2D 動畫、gazebo_labeled.mp4 同一套）
        spawn = []
        p_state = self.__dict__.setdefault("_mk_patrol", {})
        for u in plan.get("dog") or []:
            pts = u.get("patrol") or []
            log = os.path.join(self.run.out, f"dog_bt_{u['ns']}.log")
            if not pts or not os.path.exists(log):
                continue
            with open(log, encoding="utf-8", errors="replace") as fh:
                ivs = dog_patrol.done_intervals(dog_patrol.parse(fh), [q["name"] for q in pts])
            for q in pts:
                is_done = dog_patrol.is_done(ivs.get(q["name"], []), now)
                if p_state.get(q["name"], False) == is_done:
                    continue
                p_state[q["name"]] = is_done
                if is_done:
                    remove.append(f"task_{q['name']}")
                else:
                    spawn.append(f"patrol_scenario.sh mark-at {q['x']:g} {q['y']:g} {q['name']} P")
        # 無人機的例行巡邏點（2026-11-30 使用者：照狗）：一開始都顯示；無人機離開這點、前往下一點時刪掉，
        # 下一圈再前往這點時重新生成。依 ros_bridge 記的 patrol（/uavN/patrol_goal）
        u_last = self.__dict__.setdefault("_mk_upatrol", {})
        u_i = self.__dict__.setdefault("_mk_upatrol_i", [0])
        routine = {q["name"]: q for q in plan.get("routine") or []}
        evs = self.run.events
        for e in evs[u_i[0]:]:
            if e["kind"] != "patrol" or not isinstance(e.get("uav"), int) or e["uav"] not in self.env.ids:
                continue
            pt, prev = e.get("point") or "", u_last.get(e["uav"], "")
            if not pt or pt == prev:
                continue
            if prev in routine:
                remove.append(f"task_{prev}")
            if pt in routine and p_state.get(("uav", pt)) is True:
                q = routine[pt]
                spawn.append(f"patrol_scenario.sh mark-at {q['x']:g} {q['y']:g} {pt} G")   # 無人機巡邏點：綠色
            p_state[("uav", prev)] = True
            p_state[("uav", pt)] = False
            u_last[e["uav"]] = pt
        u_i[0] = len(evs)
        if spawn:
            self.env.exec(self.env.sim(), " ; ".join(spawn), detach=True, env={"CBBA_SCENARIO": self.cfg["demo"]["world"]})
        if remove:
            # 背景執行（gz model --list＋remove 要 1～2 s，不擋主迴圈）
            self.env.exec(self.env.sim(), "patrol_scenario.sh remove " + " ".join(remove), detach=True,
                          env={"CBBA_SCENARIO": self.cfg["demo"]["world"]})
            self.reply(f"  {now - t0:5.1f} s  做完，Gazebo 刪掉標記：{' '.join(remove)}")
        if spawn:
            self.reply(f"  {now - t0:5.1f} s  狗下一圈出發，Gazebo 重新生成巡檢點：" +
                       " ".join(c.split()[4] for c in spawn))

    # ------------------------------------------------------------------ 100% 斷網（情境檔的 blackout，2026-11-09）
    def blackout_cfg(self):
        return (self.scenario or {}).get("blackout")

    def blackout_open(self):
        """斷網還沒開始或還在斷：主迴圈不能結束"""
        b = getattr(self, "_bo", None)
        return bool(self.blackout_cfg()) and (b is None or "t1" not in b)

    def holders_now(self, plan):
        """現在手上有 CBBA 任務的載具：{名稱: task_id}（無人機看 current_task、狗看 dog_assigned 的最後一筆）"""
        none = self.cfg["fields"]["no_task_id"]
        out = {f"uav{v}": t for v, (t, _, _) in self.run.assigned.items() if t not in (None, none)}
        last = {}
        for e in self.run.events:
            if e["kind"] == "dog_assigned":
                last[e["dog"]] = e["msg"].get(self.cfg["fields"]["task_id"], 0)
        dog_name = {d["id"]: f"dog{i + 1}" for i, d in enumerate(sorted(plan.get("dog") or [], key=lambda d: d["id"]))}
        out.update({dog_name.get(d, f"dog{d}"): t for d, t in last.items() if t not in (None, none, 0)})
        return out

    def blackout_watch(self, plan, t0):
        """週計畫第 5 週「100% 斷網 → 兩機退化成本機單機、安全完成手頭任務」的 demo 版（使用者 2026-11-09：只驗證任務退化，
        避碰是 BT 的事——斷網時位置廣播也斷，無人機看不到彼此）。情境檔 blackout：
          after "dog_busy"（預設）：有一隻狗在做 CBBA 的地面任務、而且有無人機在做任務時才斷（空地手上都有任務）；
                 等到開始後 max_wait 秒還沒有就照樣斷；"at"：開始後 at 秒斷
          sec：斷多久（所有無人機、狗的容器 mesh_tc.sh set 100）"""
        cfg = self.blackout_cfg()
        if not cfg:
            return
        env, now = self.env, time.time()
        b = getattr(self, "_bo", None)
        # 2026-12-11：閘道（cbba_gcs，也在 mesh 上）也斷——不斷的話機器人還收得到閘道，不是全部斷網
        gcs = getattr(getattr(self, "gcs", None), "gcs", None)
        conts = list(dict.fromkeys([env.uav(v) for v in env.ids] + (env.dog_containers() if plan.get("dog") else []) +
                                   ([gcs] if gcs else [])))
        if b is None:
            held = self.holders_now(plan)
            after = cfg.get("after", "dog_busy")
            due = now - t0 >= cfg.get("at", 0.0) and (
                after == "at" or (any(k.startswith("dog") for k in held) and any(k.startswith("uav") for k in held)) or
                now - t0 >= cfg.get("max_wait", 240.0))
            if not due:
                return
            t_cut = time.time()          # 6 個容器逐一 docker exec 要 1～2 s：時刻記開始斷的那一刻
            for c in conts:
                env.exec(c, "mesh_tc.sh set 100", check=False)
            self._bo = b = dict(t0=t_cut, t0_done=time.time(), sec=float(cfg.get("sec", 20.0)), held=held,
                                containers=conts)
            plan["blackout"] = b
            self.reply(f"  {b['t0'] - t0:5.1f} s  ⚡ 100% 斷網 {b['sec']:g} s（{len(conts)} 個容器）；手上的任務："
                       + ("、".join(f"{k} {t:08X}" for k, t in sorted(held.items())) or "沒有"))
            return
        if "t1" not in b and now - b["t0"] >= b["sec"]:
            b["t1"] = time.time()        # 恢復的時刻記開始清的那一刻（原本記清完，第一個容器已經恢復約 1 s，B3 出現負數）
            for c in b["containers"]:
                env.exec(c, "mesh_tc.sh clear")
            b["t1_done"] = time.time()
            self.reply(f"  {b['t1'] - t0:5.1f} s  ⚡ 恢復連線")

    def dog_reports(self, plan):
        """狗的 cbba_node 收到 BT 回報成功的紀錄：{task_id: [(牆上時間, dogN)]}（dog_cbba_<ns>.log 的
        「task_result XXXXXXXX：success 1」；ros_bridge 沒有訂狗的 task_result，2026-11-09）"""
        out = {}
        for i, d in enumerate(sorted(plan.get("dog") or [], key=lambda d: d["id"])):
            path = os.path.join(self.run.out, f"dog_cbba_{d['ns']}.log")
            if not os.path.exists(path):
                continue
            for line in open(path, encoding="utf-8", errors="replace"):
                # task_id 的寫法：協定版本 4 起 log 印「建立者.世代.流水號」（00C8.0001.00000005），舊型 ID 是 8 位十六進位
                m = re.search(r"\[(\d+\.\d+)\] \[[^\]]+\]: task_result "
                              r"([0-9A-F]{4}\.[0-9A-F]{4}\.[0-9A-F]{8}|[0-9A-F]{8})：success 1", line)
                if m:
                    c = m.group(2).split(".")
                    tid = int(c[0], 16) << 48 | int(c[1], 16) << 32 | int(c[2], 16) if len(c) == 3 else int(c[0], 16)
                    out.setdefault(tid, []).append((float(m.group(1)), f"dog{i + 1}"))
        return out

    def check_blackout(self, plan, t0):
        """B1～B4（情境檔有 blackout 時）"""
        b, res, run = plan.get("blackout"), self.res, self.run
        if not b:
            if self.blackout_cfg():
                res.add("B0", "100% 斷網", "FAIL", "沒有斷網（條件一直沒達成，也沒到 max_wait）")
            return
        f_id, f_ok, none = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"], self.cfg["fields"]["no_task_id"]
        cut, back = b["t0"], b.get("t1", time.time())
        dog_name = {d["id"]: f"dog{i + 1}" for i, d in enumerate(sorted(plan.get("dog") or [], key=lambda d: d["id"]))}
        held_by = {}                                     # task → [(開始拿著的時刻, 名稱)]
        for (t, v, task, _) in run.history:
            if task not in (None, none) and t >= cut - 0.5:
                held_by.setdefault(task, []).append((t, f"uav{v}"))
        for e in run.events:
            if e["kind"] == "dog_assigned" and e["t"] >= cut - 0.5:
                task = e["msg"].get(f_id, 0)
                if task not in (None, none, 0):
                    held_by.setdefault(task, []).append((e["t"], dog_name.get(e["dog"], f"dog{e['dog']}")))
        for k, task in b["held"].items():
            held_by.setdefault(task, []).insert(0, (cut, k))
        ground_ids = {e["msg"].get(f_id) for e in self.ground_tasks(t0)}
        reports = self.dog_reports(plan)                 # 狗回報成功：{task: [(t, dogN)]}
        for e in run.events:
            if e["kind"] == "result" and e["msg"].get(f_ok) is True:
                reports.setdefault(e["msg"].get(f_id), []).append((e["t"], f"uav{e['uav']}"))
        closed_t = {}
        for e in run.events:
            if e["kind"] == "closed" and e["msg"].get("status") == 1:
                closed_t.setdefault(e["msg"].get(f_id), e["t"])
        # 任務的優先級（2026-12-11）：失聯接手的時限依優先級（cbba_node 的 takeover_by_priority，預設 P0 10、P1 15、P2／P3 30 s）。
        # 新流程裡火警的空中監看、地面確認都是 P0，斷網比時限長時被接手是設計（火警寧可重複），不再只看「地面任務」
        prio = {}
        for e in run.events:
            if e["kind"] in ("assigned", "dog_assigned"):
                t_id = e["msg"].get(f_id)
                if t_id not in (None, none, 0) and "priority" in e["msg"]:
                    prio.setdefault(t_id, int(e["msg"]["priority"]))
        takeover = [10.0, 15.0, 30.0, 30.0]

        def limit(task):
            return takeover[min(prio.get(task, 3), 3)]

        def taken_over(task):
            """斷網中、時限到了之後有別台接手"""
            hs = held_by.get(task, [])
            if not hs:
                return None
            first = hs[0][1]
            later = [t for t, n in hs if n != first and t >= cut + limit(task) - 0.5]
            return min(later) if later else None
        # B1 手上的任務由原本那台做完（斷網比失聯接手時限長、被別台接手的：設計，不算 FAIL）
        lines, bad = [], []
        for k, task in sorted(b["held"].items()):
            # 原本那台自己回報成功的時刻（狗原本用全隊的 task_closed，會算到別隻狗做完的時間）
            tdone = min((t for t, who in reports.get(task, []) if who == k and t >= cut - 0.5), default=None)
            when = ("斷網中" if tdone is not None and tdone <= back else "恢復後") if tdone is not None else None
            tk = taken_over(task) if tdone is None else None
            lines.append(f"{k} {task:08X} " + (f"{when}做完（{tdone - cut:.1f} s）" if when else
                         (f"斷網 {tk - cut:.1f} s 後由別台接手（P{prio.get(task, 3)} 的失聯接手時限 {limit(task):g} s，設計）"
                          if tk else "沒做完")))
            if tdone is None and tk is None:
                bad.append(k)
        res.add("B1", "100% 斷網：手上的任務由原本那台做完", "FAIL" if bad else "PASS",
                f"斷網 {b['sec']:g} s，" + ("；".join(lines) if lines else "斷網時沒有人手上有任務"))
        # B2 斷網中沒有重複認領（持有者失聯 takeover_fire 10 s 後別台接手火警是設計：火警寧可重複，列 INFO）
        dup_bad, dup_design = [], []
        for task, hs in held_by.items():
            names = list(dict.fromkeys(n for _, n in hs))
            if len(names) < 2:
                continue
            second = min(t for t, n in hs if n != names[0])
            if not (cut - 0.5 <= second <= back + 5.0):
                continue
            done_by = list(dict.fromkeys(who for t, who in sorted(reports.get(task, [])) if t >= cut - 0.5))
            text = (f"{task:08X}：派給 {'、'.join(names)}（第二台在斷網後 {second - cut:.1f} s 拿到），"
                    f"做完的 {'、'.join(done_by) or '沒有'}" + (f"（重複執行 {len(done_by) - 1} 次）" if len(done_by) > 1 else ""))
            (dup_design if second - cut >= limit(task) - 0.5 else dup_bad).append(text)
        res.add("B2", "100% 斷網：沒有重複認領", "FAIL" if dup_bad else "PASS",
                ("重複：" + "；".join(dup_bad) if dup_bad else "斷網中、恢復後 5 s 內每個任務只有一台拿過") +
                ("；失聯接手（設計：持有者失聯超過時限 P0 10、P1 15、P2／P3 30 s 後別台接手，火警寧可重複）：" + "；".join(dup_design)
                 if dup_design else ""))
        # B3 恢復後一致：斷網中做完的任務，恢復後每台無人機都收到 task_closed
        # 斷網中有人回報做完的任務（無人機、狗）：恢復後多久每台無人機都收到 task_closed
        done_in = {task: min(t for t, _ in rs) for task, rs in reports.items() if any(cut <= t <= back for t, _ in rs)}
        late = []
        for task in done_in:
            ts = [run.closed.get(v, {}).get(task) for v in self.env.ids]
            if any(t is None for t in ts):
                late.append(f"{task:08X}（{sum(t is None for t in ts)} 台不知道）")
        sync = {task: max(run.closed[v][task] for v in self.env.ids) - back for task in done_in
                if all(task in run.closed.get(v, {}) for v in self.env.ids)}
        res.add("B3", "100% 斷網：恢復後全隊一致（斷網中做完的，每台都知道）", "FAIL" if late else "PASS",
                (f"斷網中做完 {len(done_in)} 個；" if done_in else "斷網中沒有做完的任務；") +
                ("沒有同步：" + "、".join(late) if late else
                 "；".join(f"{task:08X} 恢復後 {max(dt, 0.0):.1f} s 每台都收到 task_closed" +
                          ("（斷網中做完的回報版本較舊、被拒收，等接手的那台做完才結束）"
                           if dt > 5.0 and len(reports.get(task, [])) > 1 else "")
                          for task, dt in sync.items())),
                resync=max(sync.values()) if sync else None)
        # B4 斷網中發現的火（新的地面任務）：恢復後由狗接走、處理完
        found = [e for e in self.ground_tasks(t0) if cut <= e["t"] <= back]
        lines = []
        for e in found:
            task = e["msg"].get(f_id)
            first_dog = min((t for t, n in held_by.get(task, []) if n.startswith("dog")), default=None)
            lines.append(f"{task:08X}（{e['uav'] if isinstance(e['uav'], str) else 'uav%d' % e['uav']} 發現）：" +
                         (f"狗在斷網後 {first_dog - cut:.1f} s 接走" if first_dog else "沒有狗接") +
                         (f"、處理完" if task in closed_t else "、沒處理完"))
        res.add("B4", "100% 斷網：斷網中發現的火，恢復後由狗接走", "INFO",
                "；".join(lines) if lines else "斷網中沒有發現新的火")

    def check_manual(self, items, plan, t0, closed_at):
        """新的模擬端測試（2026-10-20）的紀錄：M1 做 G 的那台轉去 M、G 交還由誰接手；M2 去 M 時看到火 → 火警 BT、M 延遲多久；
        M3 之後插入的任務由誰做、當時在做什麼。**都是 INFO**（使用者：延遲、交還是要通知地面站的現象，不是錯誤；
        跑的時候 ground_station_watch 已經在 terminal 印警告），只列出發生了什麼"""
        run, res = self.run, self.res
        f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
        names = {p["task_id"]: p["point"] for p in plan["patrol"]}

        def results(tid, ok):
            return [e for e in run.events if e["kind"] == "result" and e["msg"].get(f_id) == tid and e["msg"].get(f_ok) is ok]

        finished = {}      # 人工指派 → 完成的時刻（BT 的「平板任務 N 完成」）
        for it in (i for i in items if i["kind"] == "manual"):
            if it.get("pair"):
                if "uav" not in it:
                    res.add("X1", f"對調 {it['name']}", "INFO", f"沒有下指派（{it.get('skipped', '時限內條件沒有成立')}）")
                    continue
                best, notes = self.pair_report(it, t0)
                done = "都完成" if self.manual_finished(it) else "沒有都完成"
                res.add("X1", f"對調 {it['name']}：兩台互相飛到對方的位置（正面交會）→ 避碰", "INFO",
                        f"{it['t'] - t0:.1f} s uav{it['uav']} ({it['xb']:g}, {it['yb']:g}) ↔ uav{it['uav_b']} "
                        f"({it['x']:g}, {it['y']:g})，相距 {it['dist']:.1f} m；" +
                        (f"兩台最近 {best[0]:.2f} m（{best[1] - t0:.1f} s）" if best else "沒有位置紀錄") +
                        f"；{done}" + ("；" + "／".join(notes[:6]) if notes else "；BT 沒有記到避碰"))
                continue
            if "uav" not in it:
                res.add("M1", f"人工指派 {it['name']}", "INFO", "沒有下指派（等不到有一台在做固定任務）")
                continue
            v, held, hp, n = it["uav"], it.get("held"), it.get("from"), it.get("n")
            rec = next((m for m in plan.get("manual", []) if m.get("name") == it["name"]), {})
            back = [e for e in results(held, False) if e["uav"] == v] if held else []
            why = back[0]["msg"].get("detail", "") if back else ""
            by = [e["uav"] for e in results(held, True)] if held else []
            ok1 = bool(rec.get("ok")) and (not held or ("PREEMPTED_BY_MANUAL" in why and bool(by) and by[0] != v))
            text = (f"{it['t'] - t0:.1f} s uav{v}" + (f"（在做 {hp}）" if hp else "（手上沒有 CBBA 任務）") +
                    f" ← {it['name']} ({it['x']:g}, {it['y']:g})、停留 {it['duration']:g} s：" +
                    ("接受" if rec.get("ok") else f"拒絕（{rec.get('message', '沒有回應')}）"))
            if held:
                text += (f"；{names.get(held, f'{held:08X}')} 交還（{why or '沒看到交還'}）→ " +
                         (f"uav{by[0]} 完成" if by else "沒有完成"))
            res.add("M1", f"人工指派 {it['name']}：做 G 的那台交還 G、轉去 M；G 重新競標", "INFO",
                    text + ("" if ok1 else "（和預期不同，看 log）"))

            logs = self.manual_log(v)
            delay = [x for _, x in logs if f"manual_{n} 延遲" in x]
            resume = [x for _, x in logs if f"manual_{n} 繼續" in x or f"manual_{n} 完成" in x]
            fin = [t for t, x in logs if f"平板任務 {n} 完成" in x]
            if fin:
                finished[it["name"]] = (v, fin[0])
            fire = next((f for f in plan["fires"] if f.get("manual") == it["name"]), None)
            if fire:
                gt, who = fire.get("ground_task"), fire.get("reported_by")
                tc = closed_at(gt) if gt else None
                # 2026-11-26 新流程：看到火只送偵測（event_manager 派 fire_response），M 不延遲、不懸停監控
                ok2 = who == v and bool(tc) and bool(fin)
                text = (f"火 {fire['name']}（{fire.get('where', '')}）：" +
                        (f"{who if isinstance(who, str) else f'uav{who}'} 發現、發布地面任務 {gt:08X}" if gt else "沒有人發現") +
                        (f"（不是被指派的 uav{v}）" if who and who != v else "") +
                        (f"；狗處理完 {tc - t0:.1f} s" if tc else "；地面任務沒有結束") +
                        (f"；{it['name']} 完成 {fin[0] - t0:.1f} s（指派後 {fin[0] - it['t']:.1f} s）" if fin else
                         f"；{it['name']} 沒有完成") +
                        (f"；延遲訊息：{delay[0]}" + (f"／{resume[-1]}" if resume else "") if delay else ""))
                res.add("M2", f"去 {it['name']} 時看到火 → 偵測 → event_manager 派 fire_response（{it['name']} 照做）", "INFO",
                        text + ("" if ok2 else "（和預期不同，看 log）"))
            else:
                res.add("M2", f"{it['name']} 完成", "INFO",
                        "這次沒有放火；" + (f"{it['name']} 完成 {fin[0] - t0:.1f} s" if fin else f"{it['name']} 沒有完成"))

        for it in items:
            if it["kind"] != "task" or not it.get("via") or not it.get("done"):
                continue
            p = next((p for p in plan["patrol"] if p["point"] == it["name"]), None)
            h, i = it["via"]
            ok_runs = results(p["task_id"], True) if p else []
            who = ok_runs[0]["uav"] if ok_runs else i
            best, notes = self.pair_report(dict(uav=who, uav_b=h, t=p["t"] if p else it.get("ready_t", t0)), t0)
            res.add("X1", f"{it['name']} 放在懸停的 uav{h} 後方：航線經過它 → 避碰", "INFO",
                    f"{(p['t'] if p else t0) - t0:.1f} s 插入 {it['name']}，預期 uav{i} 接、經過 uav{h}；" +
                    (f"uav{who} 完成" if ok_runs else f"{it['name']} 沒有完成") + "；" +
                    (f"兩台最近 {best[0]:.2f} m（{best[1] - t0:.1f} s）" if best else "沒有位置紀錄") +
                    ("；" + "／".join(notes[:6]) if notes else "；BT 沒有記到避碰"))

        for it in items:
            if it["kind"] != "task" or not it.get("after_manual") or not it.get("done"):
                continue
            p = next((p for p in plan["patrol"] if p["point"] == it["name"]), None)
            ok_runs = results(p["task_id"], True) if p else []
            if not ok_runs:
                res.add("M3", f"插入 {it['name']}", "INFO", f"{it['name']} 沒有完成")
                continue
            u, ins = ok_runs[0]["uav"], p["t"]
            # T 由沒任務的那台直接做，或排在手上的任務（鎖定中、同級不搶占）後面、做完才開始（2026-10-20 使用者）：
            # 看那台的 current_task 換成 T 的那一刻，前一個任務已經回報完成、而且不在人工指派中
            hist = [h for h in run.history if h[1] == u]
            k = next((i for i, h in enumerate(hist) if h[2] == p["task_id"]), None)
            start_t = hist[k][0] if k is not None else None
            before = next((h[2] for h in reversed(hist[:k]) if h[2] not in (0, p["task_id"])), 0) if k else 0
            before_done = before == 0 or any(e["t"] <= start_t + 0.5 for e in results(before, True))
            at_ins = [h for h in hist if h[0] <= ins]
            cur = at_ins[-1][2] if at_ins else 0
            cur_done = cur == 0 or any(e["t"] <= ins for e in results(cur, True))
            m = next(((fv, ft) for _, (fv, ft) in finished.items() if fv == u), None)
            manual_busy = start_t is not None and any(
                i["kind"] == "manual" and i.get("uav") == u and i.get("t", math.inf) <= start_t and
                not (m and m[1] <= start_t) for i in items)
            state = ("閒著" if cur == 0 else f"{names.get(cur, f'{cur:08X}')} 已完成" if cur_done else
                     f"還在做 {names.get(cur, f'{cur:08X}')}，T 排在後面")
            ok3 = start_t is not None and before_done and not manual_busy
            res.add("M3", f"插入 {it['name']}：由沒任務的那台做，或排在手上的任務後面、做完才開始（不打斷）", "INFO",
                    f"{ins - t0:.1f} s 插入 {it['name']} ({p['x']:g}, {p['y']:g}) → uav{u}；插入時 {state}" +
                    (f"；{start_t - t0:.1f} s 開始做 {it['name']}" if start_t else "；沒看到開始") +
                    ("" if before_done else f"（{names.get(before, f'{before:08X}')} 還沒完成就換成 T）") +
                    ("；開始時還在人工指派中" if manual_busy else "") + "，完成" +
                    ("" if ok3 else "（和預期不同，看 log）"))

    # ------------------------------------------------------------------ 手動插入（--interactive，2026-10-14）
    CONSOLE_HELP = (
        "  手動插入（另開一個 terminal：python3 docker/itest/insert.py；或直接在這裡輸入後按 Enter）：\n"
        "    t [x y] [d=秒]    任務點（藍色平台）；不給 x y = 範圍內隨機\n"
        "    t G2 [d=秒]       用場景的點名\n"
        "    tf [x y] [d=秒]   任務點、而且那裡起火（飛到時看到火 → 發布地面任務 → 監控到狗處理完）\n"
        "    f [x y]           只起火、不建任務（無人機路過或到附近時發現）\n"
        "    m uav2 [x y] [d=秒]   人工指派（地面站／平板）：指定那台去那裡停留，期間不參與 CBBA；做完自動回到 CBBA\n"
        "    m dog51 R3 [d=秒]     狗也可以（dog50～52 或 v60、v60_1…）；m uav2 clear 提早解除\n"
        "    l 列出  a 範圍  h 說明  q 不再插入（做完就結束）")

    # 第二個 terminal（insert.py）和 itest 之間的檔案：insert.py 把指令一行一行加到 commands.txt，
    # itest 讀新的行、處理，回覆寫到 replies.txt（insert.py 讀回來印）；session.json 表示有一個 --interactive 在跑
    IA_DIR = os.path.join(HERE, "out", "interactive")

    def ia_open(self):
        os.makedirs(self.IA_DIR, exist_ok=True)
        for name in ("commands.txt", "replies.txt"):
            open(os.path.join(self.IA_DIR, name), "w", encoding="utf-8").close()
        self.ia_pos = 0
        self.ia_session(ready=False)

    def ia_session(self, ready):
        with open(os.path.join(self.IA_DIR, "session.json"), "w", encoding="utf-8") as f:
            json.dump(dict(pid=os.getpid(), out=self.run.out, area=self.area, ready=ready,
                           world=self.cfg["demo"]["world"]), f, ensure_ascii=False)

    def ia_close(self):
        try:
            os.remove(os.path.join(self.IA_DIR, "session.json"))
        except OSError:
            pass

    def reply(self, text):
        """回覆：印在這個 terminal，--interactive 時也寫給第二個 terminal（insert.py）"""
        print(text)
        if self.interactive:
            with open(os.path.join(self.IA_DIR, "replies.txt"), "a", encoding="utf-8") as f:
                f.write(text + "\n")

    def console(self, items, plan, t0, pts):
        """非阻塞地讀指令（第二個 terminal 的 insert.py 寫的 commands.txt，或這個 terminal 的輸入），插入任務或起火點"""
        if self.console_done:
            return
        lines = []
        path = os.path.join(self.IA_DIR, "commands.txt")
        try:
            with open(path, encoding="utf-8") as f:
                f.seek(self.ia_pos)
                chunk = f.read()
            done = chunk.rfind("\n") + 1           # 只處理完整的行
            self.ia_pos += len(chunk[:done].encode("utf-8"))
            lines += chunk[:done].splitlines()
        except OSError:
            pass
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if line:
                lines.append(line)
        for line in lines:
            if not self.console_done:
                self.handle_cmd(line, items, plan, t0, pts)

    def handle_cmd(self, line, items, plan, t0, pts):
        words = line.split()
        if not words:
            return
        self.reply(f"> {line.strip()}")
        cmd, args = words[0].lower(), words[1:]
        dur = self.cfg["demo"]["duration"]
        rest = []
        for a in args:
            if a.startswith("d="):
                try:
                    dur = float(a[2:])
                except ValueError:
                    self.reply(f"  停留秒數不是數字：{a}")
                    return
            else:
                rest.append(a)
        if cmd == "q":
            self.console_done = True
            self.reply("  不再插入；目前的任務做完就結束")
        elif cmd == "h":
            self.reply(self.CONSOLE_HELP)
        elif cmd == "a":
            x0, x1, y0, y1 = self.area
            self.reply(f"  範圍：x {x0:g}～{x1:g}、y {y0:g}～{y1:g}（隨機點離其他點 ≥ {self.min_gap:g} m）")
        elif cmd == "l":
            f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
            for p in plan["patrol"]:
                ok = any(e["kind"] == "result" and e["msg"].get(f_id) == p["task_id"] and e["msg"].get(f_ok) is True
                         for e in self.run.events)
                who = self.run.holders(p["task_id"])
                self.reply(f"  {p['point']:>4} ({p['x']:6.1f}, {p['y']:6.1f})  " +
                      ("完成" if ok else f"uav{who[0]} 執行中" if who else "等待分配"))
            for f in plan["fires"]:
                self.reply(f"  {f['name']:>4} ({f['x']:6.1f}, {f['y']:6.1f})  起火")
            for m in plan.get("manual", []):
                self.reply(f"  {m['target']:>6} " + ("解除人工指派" if m["clear"] else
                           f"人工指派 ({m['x']:6.1f}, {m['y']:6.1f}) 停留 {m['duration']:g} s") +
                           ("" if m["ok"] else f"（拒絕：{m['message']}）"))
        elif cmd == "m":
            self.manual_cmd(rest, dur, plan, t0, pts)
        elif cmd in ("t", "tf", "f"):
            xy = self.console_xy(rest, plan, pts)
            if xy is None:
                return
            x, y, known = xy
            if cmd in ("t", "tf"):
                f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]
                gap = self.min_gap
                busy = [p for p in plan["patrol"] if math.hypot(p["x"] - x, p["y"] - y) < gap and not any(
                    e["kind"] == "result" and e["msg"].get(f_id) == p["task_id"] and e["msg"].get(f_ok) is True
                    for e in self.run.events)]
                if busy:
                    self.reply(f"  ({x:g}, {y:g}) {gap:g} m 內已經有還沒做完的任務 {busy[0]['point']}，不再插入"
                               f"（同一個位置兩個任務，CBBA 會當成兩件事分配）")
                    return
            if cmd in ("tf", "f"):
                self.n_fire += 1
                self.insert_now(dict(kind="fire", name=f"F{self.n_fire}", x=x, y=y), plan, t0)
            if cmd in ("t", "tf"):
                self.n_task += 1
                name = known or f"T{self.n_task}"
                self.insert_now(dict(kind="task", name=name, x=x, y=y, known_point=bool(known), duration=dur,
                                     creator=None), plan, t0)
            items.append(dict(kind="manual", name=line.strip(), done=True))
        else:
            self.reply(f"  不認得：{line.strip()}（h 看說明）")

    def manual_cmd(self, rest, dur, plan, t0, pts):
        """人工指派（2026-10-20）：m <uavN|dogN|ns> [x y | 點名] [d=秒]，或 m <…> clear。在 sim 容器呼叫
        /<ns>/manual_override（swarm_interfaces/ManualOverride；無人機由 uav_task_manager_node、狗由 fake_dog.py 提供），
        和伯宇 BT 的平板接管同一個介面：被指派的那台交還手上的 CBBA 任務（PREEMPTED_BY_MANUAL）、mode MANUAL、做完恢復。
        每個指派編號 M1、M2…（2026-10-24 使用者：畫面上用 Mx 表示，不直接寫座標）"""
        job = self.manual_prepare(rest, dur, plan, pts)
        if job:
            self.manual_send(job)
            self.manual_record(job, plan, t0)

    def manual_prepare(self, rest, dur, plan, pts):
        """解析 m 指令 → 要送的請求（還沒送）；不合法回 None"""
        if not rest:
            self.reply("  用法：m uav2 [x y | 點名] [d=秒]，或 m uav2 clear")
            return None
        who, rest = rest[0].lower(), rest[1:]
        units = (self.cfg.get("dog") or {}).get("units") or []
        ns = None
        if who.startswith("uav") and who[3:].isdigit() and int(who[3:]) in self.env.ids:
            ns = self.cfg["vehicles"]["ns"].format(id=int(who[3:]))
        else:
            for u in units:
                if who in (u["ns"], f"dog{u['id']}"):
                    ns, who = u["ns"], f"dog{u['id']}"
        if ns is None:
            self.reply(f"  不認得 {who}：要是 " + "、".join([f"uav{v}" for v in self.env.ids] +
                                                           [f"dog{u['id']}" for u in units]))
            return None
        clear = bool(rest) and rest[0].lower() == "clear"
        job = dict(who=who, ns=ns, clear=clear, duration=dur, x=0.0, y=0.0, label="")
        if clear:
            job["req"] = "{clear: true}"
        else:
            xy = self.console_xy(rest, plan, pts)
            if xy is None:
                return None
            job["x"], job["y"] = xy[0], xy[1]
            self.n_manual += 1
            job["n"] = self.n_manual
            job["label"] = f"M{self.n_manual}"
            job["req"] = (f"{{task: {{task_id: {self.n_manual}, position: {{x: {job['x']}, y: {job['y']}, z: 0.0}}, "
                          f"duration_sec: {dur}}}, clear: false}}")
        return job

    def manual_send(self, job):
        """送出（ros2 service call，約 3～4 s；可以在不同執行緒同時送）"""
        r = self.env.exec(self.env.sim(), f"timeout 15 ros2 service call /{job['ns']}/manual_override "
                          f"swarm_interfaces/srv/ManualOverride \"{job['req']}\"")
        out = r.stdout or ""
        job["ok"] = "accepted=True" in out
        m = re.search(r"message='([^']*)'", out)
        job["message"] = m.group(1) if m else ((r.stderr or out).strip().splitlines() or ["沒有回應"])[-1]
        job["t"] = time.time()

    def manual_record(self, job, plan, t0):
        plan.setdefault("manual", []).append(dict(t=job["t"], target=job["who"], ns=job["ns"], clear=job["clear"],
                                                  x=job["x"], y=job["y"], duration=job["duration"], ok=job["ok"],
                                                  message=job["message"], label=job["label"]))
        self.reply(f"  {job['t'] - t0:5.1f} s  {job['who']} " +
                   ("解除人工指派" if job["clear"] else f"← {job['label']}（人工指派，停留 {job['duration']:g} s）") +
                   ("：" + job["message"] if job["ok"] else f"：拒絕／沒有回應（{job['message']}）"))

    def console_xy(self, rest, plan, pts):
        """指令的位置：點名、x y、或沒給（範圍內隨機）。回傳 (x, y, 點名或 None)；不合法回 None"""
        x0, x1, y0, y1 = self.area
        if len(rest) == 1:
            name = rest[0].upper()
            if name not in pts:
                self.reply(f"  沒有 {rest[0]} 這個點（{', '.join(sorted(pts))}）")
                return None
            return pts[name][0], pts[name][1], name
        if len(rest) == 2:
            try:
                x, y = float(rest[0]), float(rest[1])
            except ValueError:
                self.reply(f"  座標不是數字：{' '.join(rest)}")
                return None
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                self.reply(f"  ({x:g}, {y:g}) 在範圍外：x {x0:g}～{x1:g}、y {y0:g}～{y1:g}")
                return None
            return x, y, None
        if rest:
            self.reply("  位置要嘛給點名、要嘛給 x y、要嘛不給（隨機）")
            return None
        # 隨機：離場景的點、已插入的點、起飛點都 ≥ min_gap，不在障礙物範圍內
        taken = [(p[0], p[1]) for p in pts.values()] + [(p["x"], p["y"]) for p in plan["patrol"]] + \
            [(f["x"], f["y"]) for f in plan["fires"]] + [self.env.home(v) for v in self.env.ids]
        for _ in range(500):
            x, y = round(self.rng.uniform(x0, x1), 1), round(self.rng.uniform(y0, y1), 1)
            if not self.blocked(x, y) and all(math.hypot(x - a, y - b) >= self.min_gap for a, b in taken):
                return x, y, None
        self.reply(f"  範圍內找不到離其他點 ≥ {self.min_gap:g} m 的位置")
        return None

    # ------------------------------------------------------------------ CBF（D7，2026-10-14）
    def safe_radius(self, exec_args):
        """cbf.safe_radius：EXEC_ARGS 有給就用它，否則讀 uav_bt.yaml"""
        m = re.search(r"cbf\.safe_radius:=([0-9.]+)", exec_args or "")
        if m:
            return float(m.group(1))
        path = os.path.join(self.env.host_repo, "ros2_ws", "src", "uav_px4_bt", "config", "uav_bt.yaml")
        try:
            with open(path, encoding="utf-8") as f:
                for line in f:
                    m = re.match(r"\s*cbf\.safe_radius:\s*([0-9.]+)", line)
                    if m:
                        return float(m.group(1))
        except OSError:
            pass
        return 1.2

    def check_cbf(self, t_from, t_to, plan, t_ref=None):
        """D7：t_from 到 t_to 在空中的兩台之間的最近水平距離，和 BT 印的每次接近（「避碰：這次最接近鄰機」）。
        2026-11-29 起 t_from 是整段紀錄的開頭（含起飛後同時出發那段；原本從 CBBA 開始，看不到起飛後的交叉）；
        只算兩台都在巡檢高度附近的位置。時間標示以 t_ref（CBBA 開始）為 0，起飛那段是負的"""
        run, res = self.run, self.res
        safe = self.safe_radius(plan.get("exec_args"))
        alt = self.cfg["uav"]["altitude"]
        # 時間對齊（2026-12-11）：原本拿另一台「最後收到的位置」比（相差 0.3 s 內），兩台 3 m/s 對飛時 0.3 s 差到 1.8 m，
        # 量出來偏小（20261211_172823_demo：itest 0.79 m、BT 自己記 1.01 m）。改成用另一台前後兩筆位置線性內插到同一時刻；
        # 前後兩筆相差超過 MAX_GAP（中間缺資料）就不算。位置的時間是 ros_bridge 收到的時刻，兩台走同一條路，延遲相近
        MAX_GAP = 0.5
        track = {}
        for e in run.events:
            if e["kind"] == "pos" and t_from <= e["t"] <= t_to:
                track.setdefault(e["uav"], []).append((e["t"], e["x"], e["y"], e["z"]))
        for v in track.values():
            v.sort()

        def at(samples, t):
            """samples 在時刻 t 的內插位置（x, y, z）；t 不在兩筆之間、或兩筆差太遠 → None"""
            i = bisect.bisect_left(samples, (t,))
            if i == 0 or i >= len(samples):
                return None
            (t0, x0, y0, z0), (t1, x1, y1, z1) = samples[i - 1], samples[i]
            if t1 - t0 > MAX_GAP:
                return None
            k = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            return x0 + k * (x1 - x0), y0 + k * (y1 - y0), z0 + k * (z1 - z0)
        best = None
        for a in track:
            for b in track:
                if b <= a:
                    continue
                for t, x, y, z in track[a]:
                    q = at(track[b], t)
                    if q is None or z < alt - 1.5 or q[2] < alt - 1.5:
                        continue
                    dd = math.hypot(x - q[0], y - q[1])
                    if best is None or dd < best[0]:
                        best = (dd, t - (t_from if t_ref is None else t_ref), a, b)
        close = []
        for v in self.env.ids:
            try:
                with open(os.path.join(run.out, f"stack_uav{v}.log"), encoding="utf-8", errors="replace") as f:
                    close += [(v, float(m.group(1))) for m in re.finditer(r"避碰：這次最接近鄰機 ([0-9.]+) m", f.read())]
            except OSError:
                pass
        plan["cbf"] = dict(safe_radius=safe, min_distance=best[0] if best else None, encounters=close)
        if best is None:
            res.add("D7", "CBF 避碰：空中兩台的最近水平距離", "INFO", "沒有兩台同時在空中的資料")
            return
        ok = best[0] >= 0.9 * safe
        res.add("D7", "CBF 避碰：空中兩台的最近水平距離", "PASS" if ok else "FAIL",
                f"最近 {best[0]:.2f} m（uav{best[2]}–uav{best[3]}，" +
                (f"CBBA 開始後 {best[1]:.1f} s" if best[1] >= 0 else f"CBBA 開始前 {-best[1]:.1f} s（起飛後）") +
                f"；從起飛開始算；另一台的位置內插到同一時刻；safe_radius {safe:g} m，"
                f"門檻 0.9 × safe_radius）；BT 記到的接近 {len(close)} 次" +
                (f"：{'、'.join(f'uav{v} {x:.2f} m' for v, x in close)}" if close else
                 "（BT 只在鄰機進到 1.5 × safe_radius 內才記；CBF 在更遠處就繞開時這裡是 0，要看影片的路徑）"))

    def run_all(self):
        env, run, res = self.env, self.run, self.res
        d = self.cfg["demo"]
        dog = self.cfg.get("dog")
        mode = "custom" if self.scenario or self.interactive else (self.fire_mode or d.get("fire_mode", "point"))
        sc = self.scenario or {}
        self.fleet_override(sc.get("fleet_caps"))
        ids = env.ids
        rng = random.Random(self.seed)
        pts = self.points()
        alt = self.cfg["uav"]["altitude"]
        plan = dict(seed=self.seed, world=d["world"], speed=self.speed, mode=mode,
                    points={k: dict(x=v[0], y=v[1], tag=v[2]) for k, v in pts.items()
                            if k in d["patrol"] or k in d.get("fire_points", []) or k in d.get("side_points", [])},
                    patrol=[], fires=[dict(name=f"F{i + 1}") for i in range(d["fire_count"])], dog=None)
        if mode == "custom":
            plan["fires"] = []
            plan["scenario"] = sc
            if self.scenario:
                print(f"  自訂情境（{sc.get('_file', '--scenario')}）：{len(sc.get('tasks', []))} 個任務、"
                      f"{len(sc.get('fires', []))} 個起火點")
            if self.interactive:
                self.ia_open()
                print(f"  手動插入：另開一個 terminal 執行 python3 docker/itest/insert.py，CBBA 上線後開始接受指令"
                      f"（範圍 x {self.area[0]:g}～{self.area[1]:g}、y {self.area[2]:g}～{self.area[3]:g}）")
        elif mode == "side":
            plan["fires"] = [dict(name=n) for n in d.get("side_points", [])]
            print(f"  航線旁起火（{', '.join(d.get('side_points', []))}）：路過發現 → 轉向火點上空監控 → 狗處理完 → 回航線")
        elif mode == "point":
            print(f"  種子 {self.seed}：週計畫流程（火點在某個巡檢點上；無人機懸停監控到狗處理完、全部回起飛點）")
        else:
            print(f"  種子 {self.seed}：出發後在 {d['fire_count']} 台的航線上起火")
        # 錄影從場景開好就開始（影片看得到起飛）
        gz_video = f"{run.cout}/gazebo.mp4"
        rec = {"on": False}

        def start_recording():
            # Gazebo 開好：先鋪禁區、生成巡邏點標記（2026-11-30）
            env.exec(env.sim(), " ; ".join(world_setup), detach=True, env={"CBBA_SCENARIO": d["world"]},
                     log=f"{run.cout}/world_setup.log")
            if not self.record:
                return
            for _ in range(10):
                rec["on"] = self.gz_record(True, gz_video)
                if rec["on"]:
                    rec["t0"] = time.time()   # 下視相機的畫面照這個時間和 gazebo.mp4 對齊（demo_cameras.mp4）
                    print("  Gazebo 開始錄影（俯瞰攝影機）")
                    return
                time.sleep(2.0)
            env.exec(env.sim(), "gz service -l", log=f"{run.cout}/gz_services.log")
            print(f"  Gazebo 錄影沒有開始（俯瞰攝影機的服務沒回應；服務清單在 {run.out}/gz_services.log）；照樣繼續")
        # CBBA 等全隊都起飛到同一個高度才開始：cbba_uav.sh 的 cbba_node 等 gate 檔案出現才啟動（BT、PX4 照常起飛）
        gate, takeoff = "/tmp/cbba_demo_go", "/tmp/cbba_demo_takeoff"
        for vid in ids:
            env.exec(env.uav(vid), f"rm -f {gate} {takeoff}")
        # 展示用的 BT 參數（config 的 demo.exec_args＋情境檔的 exec_args，例如 --speed 調快時 CBF 的 influence_radius）
        # 速度不是 yaml 的 0.5 m/s 時，CBF 的 γ、influence_radius、miss_clearance 照速度算（cbf_speed_args）；
        # config、情境檔的 exec_args 接在後面，要手動蓋掉時寫在那裡
        # 場景的避碰參數（2026-12-09，yard 停機位只隔 1.5 m：safe_radius、guard_radius 調小＋進場限速）；miss_clearance 照它算
        cbf = getattr(env, "cbf", {}) or {}
        cbf_world = " ".join(f"-p cbf.{k}:={float(v):g}" if float(v) != int(float(v)) else f"-p cbf.{k}:={float(v):.1f}"
                             for k, v in cbf.items())
        # 場景直接給了 miss_clearance（yard：要比停機位間隔小）就不照速度公式算
        speed_args = "" if "miss_clearance" in cbf else cbf_speed_args(self.speed, safe_radius=float(cbf.get("safe_radius", 1.0)))
        exec_args = " ".join(a for a in (speed_args, cbf_world,
                                         d.get("exec_args", ""), sc.get("exec_args", ""))
                             if a)
        stack_env = {"CBBA_SPEED": str(self.speed), "CBBA_START_GATE": gate, "CBBA_TAKEOFF_GATE": takeoff}
        # 例行巡邏（2026-11-26 使用者：G1～G3 不再是 CBBA 任務，改成三台固定巡邏）：三台共用 G1 → G2 → G3 的環狀路線，
        # 起點依機號錯開（BT 的 patrol_start 預設），同方向繞；有 CBBA 任務、人工指派時插隊，做完接著巡
        # 2026-11-28（使用者，照狗）：場景有 worlds.<場景>.uav_patrol 時每台一條自己的固定路線、不共用點；
        # 沒有時照舊三台共用 demo.patrol 的環（起點錯開）
        per_uav = (env.cfg.get("worlds", {}).get(d["world"], {}).get("uav_patrol") or {}) if d.get("routine_patrol", True) else {}
        routes = {v: [dict(name=q["name"], x=q["x"], y=q["y"]) for q in per_uav[str(v)]] for v in ids if str(v) in per_uav}
        if not routes and d.get("routine_patrol", True):
            ring = [dict(name=n, x=pts[n][0], y=pts[n][1]) for n in d["patrol"]]
            routes = {v: ring for v in ids}
        # 缺席的無人機（uav_absent，2026-12-08）停在起降板：不巡邏、不畫它的巡邏點（沒有路線檔，cbba_uav.sh 就不巡）
        routes = {v: r for v, r in routes.items() if int(v) not in {int(a) for a in sc.get("uav_absent") or []}}
        world_setup = [   # Gazebo 開好之後做（start_recording 前）：禁狗區的範圍（2026-11-30，zone_overlay.py）
            f"python3 {env.repo}/docker/itest/zone_overlay.py --world {d['world']} "
            f"--zones {env.repo}/site-config/{d['world']}/zones.geojson"]
        plan["routine_routes"] = {str(v): r for v, r in routes.items()}
        plan["routine"] = list({q["name"]: q for r in routes.values() for q in r}.values())
        self.routine = [q["name"] for q in plan["routine"]]
        if routes:
            for v, r in routes.items():
                with open(os.path.join(run.out, f"uav_patrol_{v}.yaml"), "w", encoding="utf-8") as fh:
                    fh.write(f"# itest demo：uav{v} 的例行巡邏\ndwell_s: {float(d['duration'])}\n"
                             f"start: 0\n" if per_uav else f"# itest demo：三台共用的環（起點依機號錯開）\ndwell_s: {float(d['duration'])}\n")
                    fh.write("points:\n" + "".join(f"  - {{name: {q['name']}, x: {q['x']}, y: {q['y']}}}\n" for q in r))
            stack_env["PATROL_FILE"] = env.to_container(os.path.join(run.out, "uav_patrol_{id}.yaml"))
            # Gazebo（2026-11-30 使用者：無人機巡邏點照狗，先顯示、巡過消失）：場景固定的墊子（pad_G1、tag_G1…）拿掉，
            # 每個巡邏點生成綠色標記，marker_watch 依巡邏進度刪掉、重新生成。要等 Gazebo 開好（world_setup）
            world_setup.append("patrol_scenario.sh remove " + " ".join(f"pad_{q['name']} tag_{q['name']}"
                                                                     for q in plan["routine"]))
            world_setup += [f"patrol_scenario.sh mark-at {q['x']:g} {q['y']:g} {q['name']} G" for q in plan["routine"]]
            for v, r in routes.items():
                print(f"  例行巡邏 uav{v}：{' → '.join(q['name'] for q in r)}（每點停 {d['duration']:g} s）")
        if exec_args:
            stack_env["EXEC_ARGS"] = exec_args
            print(f"  BT 參數：{exec_args}")
        plan["exec_args"] = exec_args
        # uav_absent（2026-12-04，M3 第 5 項；12/08 使用者：畫面上要看得出只有 uav1 在飛）：缺席的停在起降板上、不起飛、
        # cbba_node 不啟動（不在機隊裡）
        absent = {int(v) for v in sc.get("uav_absent") or []}
        if getattr(self, "headless", False):
            print("  不開 Gazebo 視窗（--headless）；錄影照常（伺服器的俯瞰攝影機）")
        plan["headless"] = getattr(self, "headless", False)
        self.start_load_sampler()
        if not self.launch(headless=getattr(self, "headless", False), world=d["world"], stack_env=stack_env,
                           on_world=start_recording, together=True, takeoff_gate=takeoff, grounded=absent):
            return
        # 各台的下視相機（掃 AprilTag 的那台）也錄下來，最後和 gazebo.mp4 並排成 demo_cameras.mp4（2026-10-19）
        if self.record:
            # 2026-12-11 起各台在自己的 uav 容器錄（影像只在機內走 DDS；在 sim 訂 Gazebo 的相機會讓 PX4 的 XRCE 連線壞掉）
            for vid in ids:
                env.exec(env.uav(vid), f"exec python3 {env.repo}/docker/itest/record_cameras.py {run.cout} --ids {vid}",
                         detach=True, log=f"{run.cout}/record_cameras_uav{vid}.log")
        # 狗：Gazebo 替身＋執行者在 sim、cbba_node 在 dog.container（要在 mesh 上），和無人機的 cbba_node 同時開始。
        # 2026-11-30 起機隊固定全員上場（使用者：情境檔只提供今天發生什麼，不限制規劃器用哪一套）——原本只有情境有火
        # 才放狗，只有入侵的情境全隊沒有狗、角色全部 NO_CAPABLE
        dog_cbba = []   # 狗的 cbba_node：全部狗都就緒後和無人機的一起開始（2026-12-08）
        if dog:
            # 2026-10-20 起可以多隻（dog.units，分散在場地各處，看狗之間對火警的競標）；紀錄檔 fake_dog_<ns>.log、dog_cbba_<ns>.log
            units = dog.get("units") or [dict(ns="v60", id=50, start_xy=dog["start_xy"])]
            plan["dog"] = []
            plan["dog_detect"] = d.get("dog_detect")     # 偵測半徑（2D 動畫、gazebo_labeled.mp4 畫狗的偵測範圍，2026-11-09）
            bt = getattr(env, "dog_mode", "fake") in ("bt", "nav2")
            nav2 = getattr(env, "dog_mode", "fake") == "nav2"     # B 模式（2026-11-29）：真 Nav2＋運動學身體
            if nav2:
                self.prepare_nav2(d["world"])
            if bt:
                # TF 降頻（2026-12-11，照伯宇 12/09 的 tf_throttle）：/tf 每一對座標只留最新、50 Hz 發到 /tf_slow；
                # Python 的 TF 監聽（dog_adapter.py）改聽 /tf_slow（dog_bt.sh 的 DOG_TF_TOPIC），Nav2、C++ 的 BT 照舊聽 /tf。
                # 整個系統一個就好（多個會重複發），放 sim 容器
                env.exec(env.sim(), f"source {env.repo}/dog_ws/install/setup.bash && exec ros2 run task_manager tf_throttle",
                         detach=True, log=f"{run.cout}/tf_throttle.log")
            for u in units:
                dx, dy = u["start_xy"]
                f = dict(repo=env.repo, world=d["world"], x=dx, y=dy, ns=u["ns"], id=u["id"], speed=dog["speed"],
                         ptz=dog.get("ptz_sec", 5.0), mission=f"{env.repo}/docker/dog/idle_mission.yaml",
                         modes=",".join(getattr(self, "inspect_modes", {}).get(int(u["id"]), ["rgb"])),
                         hwfault=",".join((sc.get("hw_fault") or {}).get(str(u["id"]), [])) or "''")
                route = (env.cfg.get("worlds", {}).get(d["world"], {}).get("dog_patrol") or {}).get(u["ns"])
                patrol = []
                if bt and route:
                    # 巡邏（2026-11-05）：照伯宇的巡檢線產生任務檔（他的格式，config/MISSION_FORMAT.md），loop 一直巡。
                    # 日常巡檢的內容（2026-11-07 使用者：狗也要有任務定義，Live Agent Status 才看得到變化）：每個巡檢點
                    # 到點後 inspect（2026-11-13 前叫 ptz_inspect）雲台看最近的設備頂面、拍 1 張（伯宇的 BT 唯一的到點動作；方塊身體的假雲台等
                    # dog.ptz_sec 秒回 OK）。沒有設備清單時照舊只走路
                    name = f"dog_mission_{u['ns']}.yaml"
                    ptz_sec = float(dog.get("ptz_sec", 5.0))
                    # 巡檢點名稱每隻狗不同（2026-11-07 使用者）：照機號排序 dog1 → A1～A3、dog2 → B1～、dog3 → C1～
                    # （原本都叫 P1～P3，Live Agent Status 看起來像同一組點）
                    letter = "ABCDEFGH"[sorted(q["id"] for q in units).index(u["id"]) % 8]
                    wps = []
                    for k, (px, py) in enumerate(route):
                        e = min(self.equip, key=lambda q: math.hypot(q["x"] - px, q["y"] - py)) if self.equip else None
                        tasks = ("    tasks: []\n" if e is None else
                                 "    tasks:\n      - action: inspect\n"
                                 f"        target: {{ x: {e['x']:g}, y: {e['y']:g}, z: {e['top']:g} }}\n"
                                 f"        snapshots: 1\n        timeout: {ptz_sec + 10:g}\n")
                        wps.append(f"  - id: {letter}{k + 1}\n    goto: {{ x: {px:g}, y: {py:g}, yaw: 0.0 }}\n" + tasks)
                        patrol.append(dict(name=f"{letter}{k + 1}", x=px, y=py, inspect=e["name"] if e else None))
                    with open(os.path.join(run.out, name), "w", encoding="utf-8") as fh:
                        fh.write(f'mission: "模擬 巡檢 {u["ns"]}"\ncontext:\n  map: "{d["world"]}"\n  frame_id: "map"\n'
                                 "policy:\n  on_nav_fail: \"skip_waypoint\"\n  on_task_fail: \"skip_task\"\n"
                                 "  mission_timeout: 3600\n  loop: true\nwaypoints:\n" + "".join(wps))
                    f["mission"] = f"{run.cout}/{name}"
                    # 巡檢點在 Gazebo 標出來（2026-11-07 使用者：圖上、Gazebo 都標狗的任務）：紫色小圓盤 task_<A1>，
                    # 巡邏一直繞，做完不刪；背景一次生成，不拖慢啟動
                    env.exec(env.sim(), " ; ".join(f"patrol_scenario.sh mark-at {q['x']:g} {q['y']:g} {q['name']} P"
                                                   for q in patrol), detach=True, env={"CBBA_SCENARIO": d["world"]})
                    loop = [tuple(u["start_xy"])] + [tuple(p) for p in route]   # 不能叫 pts（上面場景點位的變數）
                    # 出生點 → 第一個點只走一次（2026-11-27：算進涵蓋範圍時，火放在出生點旁、起火時狗早就走了，沒人發現）；
                    # 涵蓋範圍只算一直在繞的巡檢線
                    self.dog_patrol_segments += list(zip(loop[1:], loop[2:])) + [(loop[-1], loop[1])]
                if bt:
                    # --dog bt（2026-10-27）：sim 放方塊身體（假 Nav2、假雲台、TF），dog.container 跑伯宇的 task_manager；
                    # 紀錄檔 dog_body_<ns>.log、dog_bt_<ns>.log。身體是狗在「現實世界」的機體，留在 sim（和 Gazebo 一樣屬於世界）
                    body = dog["bt_sim_start"].format(**f)
                    # 前方相機看人（2026-12-03）：讀現場狀態 world_now.json（start_cameras 每秒改寫；路徑先定，檔案晚一點才有）
                    pr = self.cfg["pipeline"].get("dog_person_range", 10.0)
                    if pr > 0:
                        body += (f" --persons {env.to_container(os.path.join(run.out, 'world_now.json'))} --person-range {pr:g}"
                                 f" --person-fov {self.cfg['pipeline'].get('dog_person_fov_deg', 86.0):g}")
                    if nav2:   # 身體只積分 cmd_vel；導航交給這隻狗自己的 Nav2
                        # 模擬光達（2026-12-03）：別隻狗 → /<ns>/others_scan → Nav2 的 others_layer，狗看得到彼此
                        body += " --nav2 --others " + ",".join(q["ns"] for q in units if q["ns"] != u["ns"])
                        # Nav2 在狗自己的容器（2026-12-11，docs/sim_architecture_plan.md）：原本三套都在 sim，和 Gazebo 等約 40 個
                        # DDS 程式擠在一起，程式開關時的 discovery 爆量讓 Nav2 等不到接單；身體（物理、感測器）照舊在 sim
                        env.exec(env.dog_container(u), dog["nav2_start"].format(**f, params=self.nav2_params(u["ns"], dog["speed"])),
                                 detach=True, log=f"{run.cout}/nav2_{u['ns']}.log")
                    env.exec(env.sim(), body, detach=True, log=f"{run.cout}/dog_body_{u['ns']}.log")
                    if nav2:   # costmap 要身體的 TF 才 activate，所以身體先起；BT 等 Nav2 好了再起
                        self.nav2_bringup(u["ns"])
                    # BT 和導航服務（B 模式在同一個 dog 容器；--dog bt 的假 Nav2 在 sim）：等 DDS 發現 navigate_to_pose 再起 BT（2026-11-30：s1 的 dog2 一啟動
                    # 就送第一個巡邏點，還沒發現服務 → NAV_NO_ACK，伯宇的 BT 當成內部錯誤、整個巡邏任務中止，整場停在出生點）
                    seen = env.exec(env.dog_container(u), f"for i in $(seq 1 30); do ros2 action list 2>/dev/null | "
                                    f"grep -qx '/{u['ns']}/navigate_to_pose' && exit 0; sleep 1; done; exit 1")
                    if seen.returncode != 0:
                        print(f"  ⚠ {u['ns']} 的容器 30 s 內看不到 /{u['ns']}/navigate_to_pose，照樣啟動 BT（可能一開始就中止巡邏）")
                    env.exec(env.dog_container(u), dog["bt_start"].format(**f), detach=True,
                             log=f"{run.cout}/dog_bt_{u['ns']}.log")
                else:
                    env.exec(env.sim(), dog["sim_start"].format(**f), detach=True, log=f"{run.cout}/fake_dog_{u['ns']}.log")
                # cbba_node 先不開（2026-12-08，使用者：無人機是全部起飛後才開始出價，狗也要）：原本每隻狗自己的 Nav2、BT
                # 好了就開，先好的那隻先出價；改成全部狗都就緒後，和無人機的 cbba_node 同一刻開始
                dog_cbba.append((u, f))
                # patrol：日常巡檢點（A1、A2…，2D 動畫的 Live Agent Status 用；沒有巡邏時是空的）
                plan["dog"].append(dict(ns=u["ns"], id=u["id"], x=dx, y=dy, speed=dog["speed"], patrol=patrol))
            print(f"  {'伯宇的狗 BT＋方塊身體' if bt else '假狗'} {len(units)} 隻" +
                  ("（照巡檢線巡邏）" if self.dog_patrol_segments else "（沒任務時停在原地）") + "：" +
                  "、".join(f"{u['ns']}（{u['id']}）在 ({u['start_xy'][0]:g}, {u['start_xy'][1]:g})" for u in units))
        print("  全部起飛到巡檢高度" + ("、全部狗的導航與 BT 就緒" if dog_cbba else "") + "；3 s 後無人機" +
              ("和狗" if dog_cbba else "") + "的 cbba_node 同時開始出價")
        run.sleep(3.0)
        for u, f in dog_cbba:
            env.exec(env.dog_container(u), env.reg(dog["start"].format(**f)) + env.cbba_extra(), detach=True,
                     log=f"{run.cout}/dog_cbba_{u['ns']}.log")
        # uav_absent：cbba_node 不啟動＝不在機隊裡（不出價、不收任務），入侵範本的 optional 空中角色沒有能做的載具；
        # 2026-12-08 起也不起飛（launch 的 grounded），停在起降板上
        plan["uav_absent"] = sorted(absent)
        present = [v for v in ids if v not in absent]
        for vid in present:
            env.exec(env.uav(vid), f"touch {gate}")
        if absent:
            print(f"  不參與 CBBA（缺席）：{', '.join(env.name(v) for v in sorted(absent))}")
        up = run.until(lambda: all(v in run.assigned for v in present), 20.0)
        print(f"  CBBA {'上線' if up else '20 s 內沒有全部上線'}；等 {d['start_delay']:.0f} s（互相連上）後建立固定任務")
        run.sleep(d["start_delay"])
        recording = rec["on"]

        t0 = time.time()
        plan["t0"] = t0
        self.start_cameras(plan)
        names = [n for n in d["patrol"] if n not in self.routine]   # 例行巡邏的點不建成 CBBA 任務
        if mode == "point":
            # 週計畫：火點在某個巡檢點上（紅色方塊＋tag 101），那個點也是巡檢任務；無人機飛到、懸停時看到
            f = plan["fires"][0]
            name = rng.choice(d["fire_points"])
            x, y, _ = pts[name]
            env.exec(env.sim(), f"patrol_scenario.sh fire-at {x} {y} {name}", env={"CBBA_SCENARIO": d["world"]})
            f.update(x=x, y=y, point=name, spawned=time.time())
            plan["fires"] = [f]
            names.append(name)
            print(f"  巡檢點 {name} ({x}, {y}) 起火；巡檢任務 {', '.join(names)}")
        elif mode == "side":
            # 航線旁的點起火（不建成任務）：建立巡檢任務之前就點好，飛過的那台路上看得到
            for f in plan["fires"]:
                x, y, _ = pts[f["name"]]
                env.exec(env.sim(), f"patrol_scenario.sh fire-at {x} {y} {f['name']}", env={"CBBA_SCENARIO": d["world"]})
                f.update(x=x, y=y, side=f["name"], spawned=time.time())
            where = ", ".join("%s (%g, %g)" % (f["name"], f["x"], f["y"]) for f in plan["fires"])
            print(f"  航線旁起火：{where}；巡檢任務 {', '.join(names)}")
        if mode == "custom":
            # 手動插入（沒有情境檔）時，原本的巡檢任務（demo.patrol：G1～G3）照樣一開始就建立、要做完，
            # 插入的點是加在它們之上（2026-10-15）；--no-patrol 不建；有情境檔時照情境檔
            names = [n for n in d["patrol"] if n not in self.routine] \
                if self.interactive and not self.scenario and self.with_patrol else []
            if names:
                print(f"  原本的巡檢任務：{', '.join(names)}（停留 " +
                      ", ".join(f"{n} {d.get('durations', {}).get(n, d['duration']):g} s" for n in names) + "）")
            items = self.scenario_items(sc, pts)     # 情境檔的任務、起火點（依條件插入）
        for i, name in enumerate(names):
            x, y, _ = pts[name]
            # 每個點的停留時間（config 的 demo.durations，沒有就 demo.duration）：G1 停久一點，CBBA 不會把 G2 排在同一台後面
            dur = d.get("durations", {}).get(name, d["duration"])
            tid = self.gcs.air_task(name, x, y, dur) or 0   # 閘道注入（2026-11-26）
            self.note_task(tid, x, y)
            plan["patrol"].append(dict(point=name, task_id=tid, x=x, y=y, t=time.time(), duration=dur))
        f_id, f_ok = self.cfg["fields"]["task_id"], self.cfg["fields"]["success"]

        def done(t):
            return any(e["kind"] == "result" and e["msg"].get(f_id) == t and e["msg"].get(f_ok) is True
                       and e["t"] >= t0 for e in run.events)

        def closed_at(t):
            """地面任務結束（cbba_node 的 task_closed，status DONE）的最早時刻；沒有 → None"""
            ts = [e["t"] for e in run.events if e["kind"] == "closed" and e["msg"].get(f_id) == t
                  and e["msg"].get("status") == 1]
            return min(ts) if ts else None

        departed = {}     # 固定任務 → 出發時那台的位置

        def ahead(p):
            """（航線模式）這個固定任務的執行者已經出發（飛了 fire_after 以上）、離目的地還有 fire_min_ahead 以上時，
            回傳（執行者, 目前位置, 剩下的距離），否則 None"""
            h = run.holders(p["task_id"])
            if not h or h[0] not in run.positions or h[0] in used:
                return None
            v = h[0]
            if p["task_id"] not in departed:
                departed[p["task_id"]] = run.positions[v][:2]
            sx, sy = departed[p["task_id"]]
            total = math.hypot(p["x"] - sx, p["y"] - sy)
            px, py = run.positions[v][:2]
            left = math.hypot(p["x"] - px, p["y"] - py)
            if total < 1.0 or (total - left) / total < d["fire_after"] or left < d["fire_min_ahead"]:
                return None
            return v, (px, py), left

        pending = [f for f in plan["fires"] if "spawned" not in f]
        used = set()
        deadline = t0 + max(d["timeout"], d.get("timeout_min", 0.0))
        finished = None
        settled_since = None
        if mode == "custom":
            deadline = t0 + max(sc.get("timeout", d.get("interactive_timeout", 600.0) if self.interactive else d["timeout"]),
                                d.get("timeout_min", 0.0))     # 大場景（yard）的情境檔時限至少 timeout_min
            if self.interactive:
                self.ia_session(ready=True)
                self.reply(f"  CBBA 上線，開始接受指令（最長 {deadline - t0:.0f} s；模擬電池約 12 分鐘從 100% 降到 20%、"
                           f"之後無人機會返航，長時間測試要注意）")
                print(self.CONSOLE_HELP)
        while time.time() < deadline:
            run.read()
            self.pipeline_watch(plan, t0)
            self.dog_watch(plan, t0)
            self.uav_fail_watch(plan, t0, sc)
            self.dog_restart_watch(plan, t0)
            self.marker_watch(plan, t0)
            self.blackout_watch(plan, t0)
            if mode == "custom":
                self.insert_due(items, plan, t0)
                self.ground_station_watch(plan, t0)
                self.console(items, plan, t0, pts)
            cands = [(p, a) for p in plan["patrol"] for a in [ahead(p)] if a] if pending else []
            if cands:
                p, (v, (px, py), dist) = rng.choice(cands)
                dx, dy = p["x"] - px, p["y"] - py
                f = pending.pop(0)
                k = rng.uniform(*d["fire_along"])
                off = rng.uniform(-d["fire_offset"], d["fire_offset"])
                x = round(px + dx * k - dy / dist * off, 2)
                y = round(py + dy * k + dx / dist * off, 2)
                env.exec(env.sim(), f"patrol_scenario.sh fire-at {x} {y} {f['name']}",
                         env={"CBBA_SCENARIO": d["world"]})
                f.update(x=x, y=y, on_route_of=v, route_to=p["point"], spawned=time.time())
                used.add(v)
                print(f"  {f['spawned'] - t0:5.1f} s  {f['name']} 在 uav{v}（往 {p['point']}）的航線上起火：({x}, {y})")
            g = self.ground_tasks(t0)
            all_done = all(done(p["task_id"]) for p in plan["patrol"])
            dog_done = not plan["dog"] or all(closed_at(e["msg"][f_id]) for e in g)
            waiting = mode == "custom" and (any(not it.get("done") for it in items) or not self.console_done or
                                            any(it["kind"] == "manual" and not self.manual_finished(it) for it in items))
            # 自訂情境、手動插入（2026-10-15）：任務都做完、狗也處理完之後，還沒被發現的火再等 fire_grace 秒；
            # 還是沒人發現（不在任何航線、懸停點附近）就照常結束，D2 標「沒有發現」，不卡到 timeout
            # 空中監看角色（fire_response 的 aerial_overwatch，2026-11-26）也做完、或被略過
            air_done = all(done(int(t)) or st in ("DONE", "SKIPPED", "CANCELLED", "FAILED") or
                           any(int(t) in c for c in run.closed.values())
                           for e in getattr(self, "fire_events", {}).values()
                           for r, t, st in zip(e.get("roles") or [], e.get("task_ids") or [], e.get("role_states") or [])
                           if r == self.AIR_ROLE and int(t))
            # 巡檢需求、入侵（2026-11-28）：事件派出的角色都結束（或事件已結案、等值班）才算告一段落
            busy_states = ("CANDIDATE", "VERIFYING", "CONFIRMED", "NEEDS_CHECK", "DISPATCHED", "ON_SITE", "EXECUTING")
            others_done = all(e.get("state") not in busy_states for e in (getattr(self, "all_events", None) or {}).values()
                              if e.get("event_type") != "fire") and \
                len([e for e in (getattr(self, "all_events", None) or {}).values()
                     if str(e.get("event_type", "")).endswith("inspection_request")]) >= len(plan.get("requests") or [])
            # 入侵者還在場（走路或停留中）不算做完（2026-11-30：只有入侵的情境 m1_s3_intrusion 在人一出現就結束迴圈，
            # 監視器模擬收不到人的位置、沒有偵測，D9「沒有入侵事件」）
            intruders_on = any(self.intruder_at(q, time.time()) is not None for q in plan.get("intruders") or [])
            intruders_on = intruders_on or any(d.get("task_id") and not self.role_done(d["task_id"]) or
                                               time.time() - d["t"] < 90.0 for d in plan.get("docks") or [])   # 收隊：做完、而且下達後至少 90 s（看得到降落後自動起飛）
            settled = not pending and not waiting and all_done and dog_done and air_done and others_done and \
                not intruders_on and not self.blackout_open()
            if not settled:
                settled_since = None
            elif settled_since is None:
                settled_since = time.time()
            fires_ok = len(g) >= len(plan["fires"]) or (
                mode == "custom" and settled_since is not None and time.time() - settled_since >= d.get("fire_grace", 15.0))
            if settled and fires_ok:
                finished = time.time()
                self.finished_t = finished
                # 最後一個任務做完就離開迴圈，1 s 一次的 marker_watch 還沒看到它（2026-11-07：T5 的標記沒刪）
                run.read()
                self.marker_watch(plan, t0, force=True)
                break
            if pending and all_done:
                print("  固定任務都做完了，沒有一台在航線上符合起火條件（fire_after、fire_min_ahead）")
                break
            run.sleep(0.2)
        plan["fires"] = [f for f in plan["fires"] if "spawned" in f]
        if self.interactive:
            self.reply("  不再接受指令（回起飛點、產生報告）")
            self.ia_close()

        # 做完之後回到起飛點上空（BT 的 return_home_delay）
        homes = {v: env.home(v) for v in ids}

        def at_home(v):
            p = run.positions.get(v)
            return p is not None and math.hypot(p[0] - homes[v][0], p[1] - homes[v][1]) < 1.0 and abs(p[2] - alt) < 0.8
        if finished and not self.routine:
            run.until(lambda: all(at_home(v) for v in ids), d.get("return_wait", 40.0))
            # 剛進到 1 m 內就記錄的話，報告的距離會是還在靠近的 ~0.99 m（2026-10-19）；再等最多 5 s 讓它停好，
            # 報告的才是最後停的位置。通過的條件照舊是 1 m
            def settled(v):
                p = run.positions.get(v)
                return p is not None and math.hypot(p[0] - homes[v][0], p[1] - homes[v][1]) < 0.3
            run.until(lambda: all(settled(v) for v in ids), 5.0)
        if finished and self.routine:
            run.sleep(min(60.0, d.get("return_wait", 40.0)))   # 例行巡邏：任務做完後看一段時間，確認都回到巡邏

        who = {p["task_id"]: run.ever_held(p["task_id"], t0) for p in plan["patrol"]}
        missing = [it["name"] for it in items if it["kind"] == "task" and not it.get("done")] if mode == "custom" else []
        if plan["patrol"] or missing:
            res.add("D1", f"{len(plan['patrol'])} 個巡檢任務：CBBA 分配 → 飛到 → 回報完成",
                  "PASS" if all(done(p["task_id"]) for p in plan["patrol"]) and not missing else "FAIL",
                  "；".join(f"{p['point']}→uav{'/'.join(map(str, who[p['task_id']])) or '?'}" +
                           ("" if done(p["task_id"]) else "（沒完成）") for p in plan["patrol"]) +
                  (f"；條件沒達成、沒插入：{', '.join(missing)}" if missing else ""),
                  elapsed=(finished - t0) if finished else None)
        g = self.ground_tasks(t0)
        rows = []
        for f in plan["fires"]:
            near = [e for e in g if math.hypot(e["msg"]["position"]["x"] - f["x"],
                                               e["msg"]["position"]["y"] - f["y"]) <= 2.0]
            where = (f"巡檢點 {f['point']}" if "point" in f else
                     f"航線旁 {f['side']}" if "side" in f else
                     f"自訂 ({f['x']}, {f['y']})" if f.get("custom") else f"uav{f['on_route_of']} 的航線上")
            if near:
                e = near[0]
                err = math.hypot(e["msg"]["position"]["x"] - f["x"], e["msg"]["position"]["y"] - f["y"])
                who = e["uav"] if isinstance(e["uav"], str) else f"uav{e['uav']}"
                rows.append(f"{f['name']}（{where}）：{who} 發現，起火後 {e['t'] - f['spawned']:.1f} s "
                            f"派地面角色 {e['msg'][f_id]:X}（誤差 {err:.2f} m）")
                f["ground_task"] = e["msg"][f_id]
                f["reported_by"] = e["uav"]
                f["reported_t"] = e["t"]
            else:
                rows.append(f"{f['name']}（{where}）：沒有發現")
        # --soak N（2026-12-11，完整系統的 UDP 丟包量測）：情境做完後系統照常跑（例行巡邏、偵測、CBBA），
        # 從開始取樣算起滿 N 秒才做檢查、算 L1（--hold 在 L1 之後，拉不長量測時段）
        soak_left = getattr(self, "soak", 0.0) - (time.time() - getattr(self, "udp_t0", time.time()))
        if soak_left > 0:
            print(f"  --soak：再跑 {soak_left:.0f} s（整輪 {self.soak:.0f} s）才檢查")
            run.sleep(soak_left)
        self.check_detection(plan, t0)     # E1、E2（2026-11-30）取代 D2～D4、D8、D9：照實際的事件判斷
        self.check_track_handover(plan)    # T1（2026-12-02，M3 第 4 項）
        self.check_first_seen(plan)        # E3（2026-12-03；12/04 改成「每個入侵者一個事件」）
        self.check_degrade(plan)           # F1（2026-12-04，M3 第 5 項）
        self.check_air_role_end(plan, t0)  # A1（2026-12-13，O3 甲）
        self.check_crash(plan, t0)         # U2（2026-12-15）
        self.check_stations(plan)          # S1（2026-12-07）
        self.check_team(plan, t0)          # M1（2026-12-13）
        self.check_events(plan, t0)
        self.check_dog_zones()
        self.check_dog_equipment()         # Z3（2026-12-10）
        self.check_alarm_assign(plan)      # C1（2026-12-10）
        self.check_preempt(plan)           # P1（2026-12-11）
        self.check_hw_fault(plan, t0)      # HW1～HW4（2026-12-12）
        self.check_load()                  # L1（2026-12-10）
        self.check_dog_spacing(t0)
        self.check_docks(plan, t0)
        if mode == "custom" and any(it["kind"] == "manual" for it in items):
            self.check_manual(items, plan, t0, closed_at)
        home_rows = []
        # 缺席的無人機（uav_absent）本來就停在起降板、不起飛：不算「回到起飛點上空」（2026-12-10：m3_uav_absent 三台都缺席，
        # 例行巡邏也全拿掉，掉到這一項、高度 0 被判 FAIL）
        absent = {int(a) for a in (self.scenario or {}).get("uav_absent") or []}
        flying = [v for v in ids if int(v) not in absent]
        for v in ids:
            p = run.positions.get(v)
            home_rows.append(f"uav{v} " + (f"離起飛點 {math.hypot(p[0] - homes[v][0], p[1] - homes[v][1]):.2f} m、"
                                           f"高度 {p[2]:.1f} m" if p else "沒有位置"))
        if self.routine:
            self.check_routine(plan, t0)
        elif flying:
            res.add("D5", "全部做完後回到起飛點上空", "PASS" if all(at_home(v) for v in flying) else "FAIL",
                    "；".join(home_rows) + (f"（缺席不算：{', '.join(f'uav{v}' for v in sorted(absent))}）" if absent else ""))
        self.check_cbf(0.0, time.time(), plan, t_ref=t0)   # 從起飛就算（2026-11-29）
        self.check_blackout(plan, t0)
        if plan.get("blackout"):
            # 斷網的時間軸圖（2026-11-09，plot_blackout.py）要 demo_plan.json：先寫一次（結尾會再寫完整的）
            with open(os.path.join(run.out, "demo_plan.json"), "w", encoding="utf-8") as f:
                json.dump(plan, f, ensure_ascii=False, indent=2)
            env.exec(env.sim(), f"python3 {env.repo}/docker/itest/plot_blackout.py {run.cout}",
                     log=f"{run.cout}/plot_blackout.log")

        print(f"  停 {self.hold:.0f} s 讓你看 Gazebo 畫面")
        run.sleep(self.hold)
        rec_end = time.time()
        env.pkill(env.sim(), "record_cameras.py")
        for vid in ids:
            env.pkill(env.uav(vid), "record_cameras.py")
        rec_stop = None
        if recording:
            self.gz_record(False)
            rec_stop = time.time()              # 停止指令的回覆（錄影器在 rec_end～rec_stop 之間停）
            run.sleep(3.0)                      # 存檔要一點時間
        # 錄影的開始、結束（牆上時間）：label_gazebo.py 用來把事件對到 gazebo.mp4（2026-11-05）。
        # 2026-12-08：錄影器收到開始指令後約 3 s 才開始錄，label_gazebo.py 改成對齊結束（t1、t1_stop）
        plan["record"] = dict(t0=rec.get("t0"), t1=rec_end, t1_stop=rec_stop) if recording else None
        plan["zoom"] = sc.get("zoom")       # 放大視角的區域（跑完從 gazebo.mp4 裁切，label_gazebo.py --crop）
        # 錄影當下的俯瞰鏡頭（2026-12-15：8F 的鏡頭 60 → 120 m）：label_gazebo.py 優先用它，世界檔之後改了鏡頭，舊錄影照樣對得準
        if recording:
            try:
                import label_gazebo
                cam = label_gazebo.camera(plan.get("world", ""))
                plan["overview_camera"] = list(cam) if cam else None
            except Exception:       # noqa: BLE001 —— 只是加工用的資料，讀不到就照舊在加工時讀世界檔
                pass
        # 人工指派實際做完的時刻（2026-11-07）：2D 動畫的 Live Agent Status、旗子變灰用，不再用距離猜
        # （無人機：BT log「平板任務 N 完成」；狗：mode 從 MANUAL 回到 AUTO）
        for m in plan.get("manual") or []:
            if not m.get("clear") and m.get("ok"):
                m["finished_t"] = self.manual_done_t(m)
        with open(os.path.join(run.out, "demo_plan.json"), "w", encoding="utf-8") as f:
            json.dump(plan, f, ensure_ascii=False, indent=2)

        # 俯視動畫（2026-11-27 起用 group 的版面，animate_group.py）：資料轉成 group 的格式放在 group_video/，
        # sim 容器畫每一格（PNG），主機的 ffmpeg 合成 MP4
        self.build_story(plan)             # 字幕（2026-12-08）：給 demo.mp4、gazebo_labeled.mp4
        vdir = self.write_group_video(plan, t0, rec_end)
        # write_group_video 補了火、巡檢需求處理完的時間（handled_t、resolved_t）：再存一次給 label_gazebo.py（2026-11-30）
        with open(os.path.join(run.out, "demo_plan.json"), "w", encoding="utf-8") as f:
            json.dump(plan, f, ensure_ascii=False, indent=2)
        if getattr(self, "no_video", False):
            # --no-video（2026-12-10，使用者：只要測試）：後製都在模擬結束後才做，不影響測試結果；gazebo.mp4 照錄，
            # 動畫的資料（group_video/）照寫，之後要影片時照 D6 列的指令補做
            r = subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "bid_table.py"),
                                run.out], capture_output=True, text=True)
            print(f"  出價表：{(r.stdout or r.stderr).strip()}")
            res.add("D6", "影片", "INFO",
                    "沒有做影片（--no-video）；" + ("gazebo.mp4 有錄" if os.path.exists(os.path.join(run.out, "gazebo.mp4")) else
                                                     "gazebo.mp4 沒有錄到") +
                    f"。補做：python3 docker/itest/label_gazebo.py {run.out}（加標籤）；2D 動畫：sim 容器 python3 "
                    f"docker/itest/animate_group.py {env.to_container(vdir)} --frames {run.cout}/frames，再用 ffmpeg 合成")
            return
        frames = os.path.join(run.out, "frames")
        env.exec(env.sim(), f"python3 {env.repo}/docker/itest/animate_group.py {env.to_container(vdir)} "
                 f"--frames {run.cout}/frames", log=f"{run.cout}/animate.log")
        mp4 = os.path.join(run.out, "demo.mp4")
        if os.path.isdir(frames) and os.listdir(frames):
            fps = int(open(os.path.join(frames, "fps.txt")).read().strip())
            r = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i",
                                os.path.join(frames, "%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                                "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", mp4], capture_output=True, text=True) \
                if shutil.which("ffmpeg") else None
            if r is not None and r.returncode == 0:
                shutil.rmtree(frames)
            elif r is None:
                print(f"  主機沒有 ffmpeg（sudo apt install ffmpeg），每一格留在 {frames}；裝好後：\n"
                      f"    ffmpeg -framerate {fps} -i {frames}/%05d.png -c:v libx264 -pix_fmt yuv420p {mp4}")
        # 出價表（2026-10-20）：各台 cbba_node 的「出價表」log → bids.md、bids.csv（主機、只用標準庫）
        r = subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "bid_table.py"),
                            run.out], capture_output=True, text=True)
        print(f"  出價表：{(r.stdout or r.stderr).strip()}")
        gz_ok = os.path.exists(os.path.join(run.out, "gazebo.mp4"))
        cams_mp4 = self.compose_cameras(run, self.video_start(plan, rec.get("t0")), rec_end) if gz_ok else None
        # Gazebo 影片加標籤（2026-11-05，label_gazebo.py：主機的 Pillow＋ffmpeg）→ gazebo_labeled.mp4
        labeled = None
        if gz_ok and shutil.which("ffmpeg"):
            r = subprocess.run([sys.executable, os.path.join(HERE, "label_gazebo.py"), run.out],
                               capture_output=True, text=True)
            if r.returncode == 0 and os.path.exists(os.path.join(run.out, "gazebo_labeled.mp4")):
                labeled = os.path.join(run.out, "gazebo_labeled.mp4")
            else:
                print(f"  Gazebo 影片加標籤失敗：{(r.stderr or r.stdout).strip()[-300:]}")
            zc = plan.get("zoom")
            if zc:
                # 放大視角（2026-12-08；使用者：不加鏡頭，跑完單純把那一塊放大）：從 gazebo.mp4 裁出情境檔 zoom 的區域、放大，
                # 標籤照放大後的比例畫
                r = subprocess.run([sys.executable, os.path.join(HERE, "label_gazebo.py"), run.out, "--output",
                                    "gazebo_zoom_labeled.mp4", "--crop",
                                    f"{zc['x']} {zc['y']} {zc.get('width', 24.0)}"], capture_output=True, text=True)
                if r.returncode != 0:
                    print(f"  放大視角加標籤失敗：{(r.stderr or r.stdout).strip()[-300:]}")
        res.add("D6", "影片", "INFO" if os.path.exists(mp4) and gz_ok else "FAIL",
                ("俯視動畫 demo.mp4" if os.path.exists(mp4) else f"俯視動畫沒有合成（看 {run.out}/animate.log、ffmpeg）") +
                ("；Gazebo 畫面 gazebo.mp4" if gz_ok else "；Gazebo 畫面沒有錄到") +
                ("；加標籤 gazebo_labeled.mp4" if labeled else "") +
                ("；放大視角 gazebo_zoom_labeled.mp4" if os.path.exists(os.path.join(run.out, "gazebo_zoom_labeled.mp4")) else "") +
                ("；Gazebo＋下視相機 demo_cameras.mp4" if cams_mp4 else
                 ("；下視相機沒有合成（看 compose_cameras.log、record_cameras.log）" if gz_ok and self.record else "")))

    # 影片：group 的版面（2026-11-27 使用者：demo 的影片改成 group 的格式）
    DEMO_NAMES = {"U0": "Gateway + event manager", "U1": "Takeoff", "U2": "No crash", "D1": "CBBA tasks done",
                  "E1": "Events detected", "E2": "Events handled", "Z1": "Dogs stay out of no-dog zones", "Z2": "Dogs keep apart", "Z3": "Dogs stay off equipment", "C1": "Each task to the dog with the capability", "L1": "Host load",
                  "R1": "Return to dock + auto takeoff",
                  "D5": "Routine patrol + resume", "D7": "Min separation (CBF)", "M1": "Manual dispatch",
                  "M2": "Fire on the way to M", "X1": "Pass by a hovering UAV"}

    def write_group_video(self, plan, t0, t_end):
        """把 demo 的資料轉成 animate_group.py 的格式（group_video/）：
          events.jsonl  狗的位置（dog）、指派（dog_assigned）改寫成和無人機一樣的 pos、assigned；mode 變化 → body_mode；
                        閘道收到的第一筆火的偵測 → 偵測標記（note event detection）；人工指派做完 → closed
          group_plan.json  載具、一個場景（D）、任務（CBBA 任務、fire_response 的角色、人工指派）、檢查點、影片設定
          report.json、node_*.log（出價表：各台 cbba_node 的 log）"""
        run, env = self.run, self.env
        vdir = os.path.join(run.out, "group_video")
        os.makedirs(vdir, exist_ok=True)
        f_id = self.cfg["fields"]["task_id"]
        vehicles = {str(v): {"name": env.name(v), "platform": "uav", "speed": self.speed,
                             "absent": v in (plan.get("uav_absent") or [])} for v in env.ids}   # 缺席（2026-12-08）
        dog_cfg = self.cfg.get("dog") or {}
        for i, d in enumerate(sorted(plan.get("dog") or [], key=lambda q: q["id"])):
            vehicles[str(d["id"])] = {"name": f"dog{i + 1}", "platform": "dog", "speed": dog_cfg.get("speed", 1.0)}
        events, mode = [], {}
        for e in run.events:
            k = e["kind"]
            if k == "dog":
                events.append({"kind": "pos", "uav": e["dog"], "x": e["x"], "y": e["y"], "t": e["t"]})
                m = 1 if int(e.get("mode", 0)) == 1 else 0
                if mode.get(e["dog"]) != m:
                    mode[e["dog"]] = m
                    events.append({"kind": "body_mode", "uav": e["dog"], "mode": m, "t": e["t"]})
            elif k == "dog_assigned":
                events.append({"kind": "assigned", "uav": e["dog"], "msg": e["msg"], "t": e["t"]})
            elif k in ("pos", "assigned", "closed", "teammates", "patrol"):
                events.append(e)
            elif k == "mode" and e.get("uav") in env.ids:   # 無人機的 mode（人工指派 MANUAL、急停 ESTOP）
                events.append({"kind": "body_mode", "uav": e["uav"], "mode": 1 if int(e["mode"]) != 0 else 0, "t": e["t"]})
            elif k == "progress" and int(e.get("phase", 0)) in (3, 4, 6):   # 到場、執行中、到會合點等同伴 → 影片的 on site
                events.append({"kind": "arrived", "uav": e["uav"], "task_id": int(e["task_id"]), "t": e["t"]})
        # 狗的日常巡邏點（狗 BT 的 log：「去 A2」→ 巡 A2；去 cbba_／manual_ → 不在巡）
        for dq in plan.get("dog") or []:
            log = os.path.join(run.out, f"dog_bt_{dq['ns']}.log")
            if not os.path.exists(log):
                continue
            names = {q["name"] for q in dq.get("patrol") or []}
            with open(log, encoding="utf-8", errors="replace") as fh:
                for t_, kind_, target in dog_patrol.parse(fh):
                    if kind_ == "go":
                        events.append({"kind": "patrol", "uav": dq["id"], "point": target if target in names else "",
                                       "t": t_})
        # 火、巡檢需求處理完的時間：主迴圈在事件處理完的那一刻就結束，pipeline_watch 可能還沒看到（2026-11-30：
        # 2D 影片的火一直沒消失）→ 從事件紀錄補：事件已經處理完，用它的角色任務最晚結束的時間
        ev_now = self.gcs.events_now()

        def closed_time(tid):
            ts = [c[tid] for c in run.closed.values() if tid in c]
            return min(ts) if ts else None

        def resolved_at(x, y, r):
            e = GcsPipeline.nearest_event(ev_now.values(), x, y, r)   # 自己的事件（最近的那個，2026-12-09）
            if e and e.get("state") in ("AWAITING_REVIEW", "RESOLVED"):
                ts = [closed_time(int(t)) for t in e.get("task_ids") or [] if int(t)]
                ts = [t for t in ts if t]
                return max(ts) if ts else t_end
            return None
        for f in plan["fires"]:
            if "x" in f and not f.get("handled_t"):
                f["handled_t"] = resolved_at(f["x"], f["y"], 4.0)
        for r in plan.get("requests") or []:
            if not r.get("resolved_t"):
                r["resolved_t"] = resolved_at(r["x"], r["y"], 3.0)
        # 偵測標記：每個火第一筆（誰先看到）
        dog_ids = {int(k) for k, v in vehicles.items() if v["platform"] == "dog"}
        for f in plan["fires"]:
            if "x" not in f:
                continue
            dets = [d for d in self.gcs.detections() if d["label"] == "fire" and d["x"] is not None and
                    math.hypot(d["x"] - f["x"], d["y"] - f["y"]) <= 4.0 and d["received"]]
            if dets:
                d = min(dets, key=lambda q: q["received"])
                vid = d["agent_id"] if d["agent_id"] in env.ids or d["agent_id"] in dog_ids else None
                events.append({"kind": "note", "event": "detection", "det": f["name"], "x": f["x"], "y": f["y"],
                               "label": f"fire {f['name']}", "vehicle": vid, "by": d["source"], "t": d["received"]})
                if f.get("handled_t"):   # 處理完：標記消失（2026-11-30 使用者）
                    events.append({"kind": "note", "event": "det_status", "det": f["name"], "status": "resolved",
                                   "t": f["handled_t"]})
        # 入侵者：偵測標記＋走過的路（det_move）
        for q in plan.get("intruders") or []:
            log = q.get("log") or []
            if not log:
                continue
            events.append({"kind": "note", "event": "detection", "det": q["name"], "x": log[0][1], "y": log[0][2],
                           "label": f"person {q['name']}", "vehicle": None, "by": "camera", "t": log[0][0]})
            for t_, x_, y_ in log[1:]:
                events.append({"kind": "note", "event": "det_move", "det": q["name"], "x": x_, "y": y_, "t": t_})
            events.append({"kind": "note", "event": "det_status", "det": q["name"], "status": "resolved",
                           "t": log[-1][0] + 1.0})    # 人離開現場：標記消失
        # 值班的巡檢需求（2026-11-30 使用者：無人機的情境看不出要展示什麼）：提出時出現、事件結案後消失
        for r in plan.get("requests") or []:
            events.append({"kind": "note", "event": "detection", "det": r["name"], "x": r["x"], "y": r["y"],
                           "label": f"request {r['name']}", "vehicle": None, "by": "operator", "t": r["t"]})
            if r.get("resolved_t"):
                events.append({"kind": "note", "event": "det_status", "det": r["name"], "status": "resolved",
                               "t": r["resolved_t"]})
        # 任務：CBBA 的無人機任務（P1）、事件派的角色、人工指派
        tasks = {}
        for p in plan["patrol"]:
            if p.get("task_id"):
                tasks[str(p["task_id"])] = {"label": p["point"], "segment": "D", "incident": p["point"], "priority": 1,
                                            "platform": 1, "optional": False, "precedence": 0, "t": p["t"],
                                            "x": p["x"], "y": p["y"]}
        first_seen = {e["msg"].get(f_id): e["t"] for e in run.events if e["kind"] == "new_task"}
        # event_manager 派的角色（所有事件：火、巡檢需求、入侵…；2026-11-28）：位置照各台收到的 current_task
        assigned_pos = {}
        for e in run.events:
            if e["kind"] in ("assigned", "dog_assigned") and e["msg"].get(f_id):
                assigned_pos.setdefault(int(e["msg"][f_id]), (e["t"], e["msg"].get("position") or {}))
        intr = {q["name"]: q for q in plan.get("intruders") or [] if not q.get("bystander")}
        for eid, ev in (getattr(self, "all_events", None) or {}).items():
            pos = ev.get("position") or {}
            et = ev.get("event_type", "")
            tag = next((f["name"] for f in plan["fires"] if et == "fire" and "x" in f and
                        GcsPipeline.near(ev, f["x"], f["y"], 4.0)), None) or \
                (min(((math.hypot(float(pos.get("x", 1e9)) - r["x"], float(pos.get("y", 1e9)) - r["y"]), r["name"])
                      for r in plan.get("requests") or [] if et.endswith("inspection_request") and
                      GcsPipeline.near(ev, r["x"], r["y"], 3.0)), default=(0, None))[1]) or \
                (next(iter(intr)) if et == "perimeter_intrusion" and intr else eid)
            prio = 2 if et.endswith("inspection_request") else {"fire": 0, "perimeter_intrusion": 0}.get(et, 1)
            for role, tid in zip(ev.get("roles") or [], ev.get("task_ids") or []):
                tid = int(tid)
                if not tid:
                    continue
                t_a, p_a = assigned_pos.get(tid, (first_seen.get(tid, t_end), pos))
                air = role in (self.AIR_ROLE,)
                label = f"{tag} {'air' if air else 'ground' if role in self.GROUND_ROLES else role}"
                tasks[str(tid)] = {"label": label, "segment": "D", "incident": eid, "priority": prio,
                                   "platform": 1 if air else 2 if role in self.GROUND_ROLES or role in ("front", "rear") else 0,
                                   "optional": air, "precedence": 0, "t": min(t_a, first_seen.get(tid, t_a)),
                                   "x": float(p_a.get("x", pos.get("x", 0.0))), "y": float(p_a.get("y", pos.get("y", 0.0)))}
        for k, m in enumerate(m for m in plan.get("manual") or [] if isinstance(m, dict) and m.get("ok") and not m.get("clear")):
            fake = 9_000_000 + k
            tasks[str(fake)] = {"label": m.get("label", f"M{k + 1}"), "segment": "D", "incident": "manual", "priority": 1,
                                "platform": 1, "optional": False, "precedence": 0, "t": m.get("t", t0),
                                "x": m.get("x", 0.0), "y": m.get("y", 0.0)}
            done_t = self.manual_done_t(m)
            if done_t:
                events.append({"kind": "closed", "msg": {"task_id": fake, "status": 1}, "t": done_t})
        # 情境字幕（2026-12-08，build_story）：右下那一行顯示 6 s
        for it in plan.get("story") or []:
            events.append({"kind": "note", "key": "D", "text": it["en"], "show": 6.0, "t": it["t"]})
        events.sort(key=lambda e: e.get("t", 0.0))
        with open(os.path.join(vdir, "events.jsonl"), "w", encoding="utf-8") as fh:
            for e in events:
                fh.write(json.dumps(e, ensure_ascii=False) + "\n")
        # 檢查點：照實際發生的時刻（E1 第一個地面角色、E2 最後一個地面任務結束、D1 全部做完）；其他在結尾
        rows = {r["code"]: r["status"] for r in self.res.rows}
        g = self.ground_tasks(t0)
        closed_t = [min(c[x] for c in run.closed.values() if x in c) for x in (e["msg"][f_id] for e in g)
                    if any(x in c for c in run.closed.values())]
        when = {"U0": t0, "U1": t0, "E1": min((e["t"] for e in g), default=t_end),
                "E2": max(closed_t, default=t_end), "D1": getattr(self, "finished_t", None) or t_end}
        codes = [c for c in ("U0", "U1", "D1", "E1", "E2", "Z1", "D5", "D7") if c in rows]
        checkpoints = [{"code": c, "status": rows[c], "t": max(t0, min(when.get(c, t_end), t_end)), "scene": "D"}
                       for c in codes if rows[c] in ("PASS", "FAIL")]
        d = self.cfg["demo"]
        video = {
            "title": f"UAV + Dog demo  ({d['world']}, seed {self.seed})",
            "lines": [f"{len(env.ids)} UAV + {len(dog_ids)} Dog + Gateway + event manager"
                      f"   |   PX4 SITL + uav_adapter, dog BT, real cbba_node",
                      f"Routine patrol {' -> '.join(self.routine) or 'off'}   |   CBBA tasks injected by the gateway   |   "
                      f"fires: UAV / dog / fixed camera -> event manager -> fire_response",
                      f"UAV {self.speed:g} m/s   |   real-time playback"],
            "scenes": [{"id": "D", "title": "Demo  routine patrol, CBBA tasks, fire events",
                        "note": "patrol, task switch and resume, fire detection -> ground + aerial roles",
                        "codes": codes}],
            "names": self.DEMO_NAMES,
            # 2026-11-30 使用者：禁區要看得出來（demo 一律畫所有禁入區）；巡邏點照狗（巡過消失、下一圈前往時再出現）
            "zones_all": True,
            "patrol_points": [dict(name=q["name"], x=q["x"], y=q["y"], kind="uav") for q in plan.get("routine") or []] +
                             [dict(name=q["name"], x=q["x"], y=q["y"], kind="dog") for u in plan.get("dog") or []
                              for q in u.get("patrol") or []],
            "codes": [r["code"] for r in self.res.rows if r["code"] != "D6"],
            "results_title": "Results  demo",
            "limits": f"Patrol reservation hold 5 s, wait 3 s   |   min separation threshold 0.9 x safe_radius   |   "
                      f"fire: 5 s of detections to confirm",
        }
        # 影片從起飛開始（2026-11-30 使用者：第一格無人機已經不在起降板）：例行巡邏起飛完就開始，比 CBBA 啟動（t0）
        # 早約 30 s；原本從 t0 畫，一開始無人機已經飛在半路。用第一筆無人機位置（起降板上）的時間
        t_video = min((e["t"] for e in events if e.get("kind") == "pos"), default=t0)
        t_video = min(t_video, t0)
        gplan = {"segments": [{"id": "D", "title": video["scenes"][0]["title"], "expected": "", "t0": t_video,
                               "t1": t_end}],
                 "tasks": tasks, "vehicles": vehicles, "seed": self.seed, "checkpoints": checkpoints,
                 "results": rows, "video": video}
        with open(os.path.join(vdir, "group_plan.json"), "w", encoding="utf-8") as fh:
            json.dump(gplan, fh, ensure_ascii=False, indent=1)
        with open(os.path.join(vdir, "report.json"), "w", encoding="utf-8") as fh:   # 結果頁（D6 影片這時還沒有結果）
            json.dump(self.res.rows, fh, ensure_ascii=False, indent=2)
        for name in os.listdir(run.out):   # 出價表：各台 cbba_node 的 log
            if (name.startswith("stack_uav") or name.startswith("dog_cbba_")) and name.endswith(".log"):
                shutil.copy(os.path.join(run.out, name), os.path.join(vdir, "node_" + name))
        return vdir

    def video_start(self, plan, fallback):
        """gazebo.mp4 第一格的牆上時間（2026-12-08）：錄影器收到開始指令約 3 s 後才開始錄，照 label_gazebo.py 對齊結束的
        算法推回去；算不出來（沒有 clock 事件、沒有影片）時用開始指令的時間"""
        try:
            import label_gazebo
            _, _, _, duration = label_gazebo.probe(os.path.join(self.run.out, "gazebo.mp4"))
            clock = sorted((e["t"], e["sim"]) for e in self.run.events if e.get("kind") == "clock")
            wall, _, _ = label_gazebo.wall_clock(plan, clock, duration, None, None)
            return wall(0.0)
        except (ImportError, OSError, subprocess.CalledProcessError, SystemExit, ValueError, KeyError, IndexError,
                ZeroDivisionError):
            return fallback

    def compose_cameras(self, run, t0, t1):
        """下視相機的畫面（record_cameras.py）照時間拼成三台直排（compose_cameras.py，sim 容器），主機的 ffmpeg
        再和 gazebo.mp4 左右並排成 demo_cameras.mp4（2026-10-19）。gazebo.mp4 用模擬時間錄、相機用牆上時間對齊，
        模擬比實際慢（real time factor < 1）時兩邊會慢慢差開。回傳輸出的路徑，失敗時 None"""
        env = self.env
        cams = os.path.join(run.out, "cameras")
        if t0 is None or not os.path.isdir(cams) or not shutil.which("ffmpeg"):
            return None
        # 總寬 1280（2026-10-20 使用者：1280＋相機欄的 1600 × 720 太大）：gazebo.mp4 縮到 1024 × 576、相機一欄 256 × 576
        height = 576
        env.exec(env.sim(), f"python3 {env.repo}/docker/itest/compose_cameras.py {run.cout} --start {t0:.3f} "
                 f"--end {t1:.3f} --height {height}", log=f"{run.cout}/compose_cameras.log")
        frames = os.path.join(run.out, "camframes")
        if not os.path.isdir(frames) or not os.listdir(frames):
            return None
        fps = open(os.path.join(frames, "fps.txt")).read().strip()
        out = os.path.join(run.out, "demo_cameras.mp4")
        r = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", os.path.join(run.out, "gazebo.mp4"),
                            "-framerate", fps, "-i", os.path.join(frames, "%05d.jpg"), "-filter_complex",
                            f"[0:v]scale=-2:{height}[g];[1:v]scale=-2:{height},fps=15[c];[g][c]hstack=inputs=2",
                            "-shortest", "-c:v", "libx264", "-pix_fmt", "yuv420p", out], capture_output=True, text=True)
        if r.returncode != 0:
            print(f"  下視相機合成失敗：{r.stderr.strip()[-300:]}")
            return None
        shutil.rmtree(frames, ignore_errors=True)
        shutil.rmtree(cams, ignore_errors=True)
        return out


# =============================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("suite", choices=["comm", "uav", "loss", "demo", "group"])
    ap.add_argument("--config", default=os.path.join(HERE, "config.json"))
    ap.add_argument("--only", default="")
    ap.add_argument("--kill-existing", action="store_true")
    ap.add_argument("--levels", default="0,10,30,50,70")
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--tasks", type=int, default=None,
                    help="loss：每次試驗的任務數（平均放在各台身邊，理論上每台分到 tasks／台數 個；每台最多 max_bundle 5 個）。"
                         "預設 9；有 --dogs 時 2 ×（無人機＋狗）")
    ap.add_argument("--dogs", type=int, default=0,
                    help="comm、loss：加幾隻狗（2026-11-09，第 5 週空地 CBBA）：每隻在自己的容器 cbba_dogK 跑 cbba_node（UGV），"
                         "loss 的任務改成空中＋地面（火警、巡檢）混合；要先在 docker/.env 設 DOG_COUNT 並 ./start.sh")
    ap.add_argument("--via-gateway", action="store_true",
                    help="loss：任務由閘道（cbba_gcs）注入角色組、帶 TaskSpec（2026-12-15，2-1b 的新流程）；閘道的 mesh 也一起掉包")
    ap.add_argument("--group-size", type=int, default=3,
                    help="loss --via-gateway：每組幾個角色（all-or-nothing、不同載具）；1 = 單獨任務")
    ap.add_argument("--delay", type=int, default=50)
    ap.add_argument("--jitter", type=int, default=30)
    ap.add_argument("--hold", type=float, default=10.0)
    ap.add_argument("--soak", type=float, default=0.0,
                    help="demo：從開始算滿這麼多秒才檢查（完整系統的 UDP 丟包量測，2026-12-11）")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--speed", type=float, default=None,
                    help="demo 的無人機巡航速度（m/s）；沒給時用場景的 worlds.<場景>.speed，再沒有是 3.0")
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--no-video", action="store_true",
                    help="demo：跑完不做影片（2D 動畫、加標籤、放大、相機合成；2026-12-10）。gazebo.mp4 照錄，只要測試結果時用")
    ap.add_argument("--headless", action="store_true",
                    help="demo：不開 Gazebo 視窗（2026-12-10）；錄影是伺服器的俯瞰攝影機，照常錄。用來降低負載")
    ap.add_argument("--interactive", action="store_true",
                    help="demo：起飛後在 terminal 手動插入任務點、起火點（t、tf、f；h 看說明）")
    ap.add_argument("--no-patrol", action="store_true",
                    help="demo --interactive：不建立原本的巡檢任務（G1～G3），全部由手動插入")
    ap.add_argument("--area", type=float, nargs=4, default=None, metavar=("X0", "X1", "Y0", "Y1"),
                    help="demo：手動、隨機插入的範圍（預設 config 的 demo.area）")
    ap.add_argument("--scenario", default=None,
                    help="demo：自訂情境檔（JSON，任務、起火點、插入時機；範例在 docker/itest/scenarios/）")
    ap.add_argument("--fire-mode", choices=["point", "route", "side"], default=None,
                    help="demo 的起火方式（預設照 config.json 的 demo.fire_mode）：point 巡檢點上、route 航線上、"
                         "side 航線旁的固定點（demo.side_points）")
    ap.add_argument("--world", default=None,
                    help="demo 的場景（預設 config 的 demo.world＝demo_site）；yard = 伯宇的變電所（出生在起降板、巡檢高度 8 m，"
                         "設定在 config 的 worlds.yard）")
    ap.add_argument("--executor", choices=["task_manager", "adapter"], default="task_manager",
                    help="uav、demo：無人機的執行端（task_manager = uav_adapter＋正式 BT，預設；adapter = 只有 uav_adapter）。"
                         "備用 BT（bt）2026-11-26 刪掉")
    ap.add_argument("--no-restart", action="store_true",
                    help="loss：每個掉包率不重新啟動 cbba_node（2026-10-27 起預設重新啟動；要重現長時間累積的問題時用）")
    ap.add_argument("--gdb", action="store_true",
                    help="comm、loss：cbba_node 在 gdb 底下跑，當掉時 backtrace 印在 node_uavN.log（2026-10-27；要 RelWithDebInfo 編譯）")
    ap.add_argument("--gz-state-log", action="store_true",
                    help="demo：Gazebo 伺服器另外存狀態紀錄（out/<run>/gz_log），跑完可以用 docker/itest/gz_replay.sh 重播、"
                         "錄俯瞰攝影機（2026-12-13，錄影改成事後重播的試驗）")
    ap.add_argument("--node-param", action="append", default=[], metavar="KEY=VALUE",
                    help="comm、loss：每台 cbba_node 多加的參數（可以給多次），例如 --node-param resend_gap=0.5 "
                         "--node-param completion_retry=0.5；記在 trials.csv、levels.csv 的 node_params，"
                         "plot_loss.py 給多個目錄時依它分成不同的線（2026-11-04）")
    ap.add_argument("--dog", choices=["fake", "bt", "nav2"], default="fake",
                    help="demo 的狗：fake = fake_dog.py（直線、BT 邏輯是我們寫的，預設）；bt = 伯宇的狗 BT（task_manager）＋"
                         "方塊身體 fake_nav_body.py（假 Nav2、假雲台），要先在 uav1 容器 dog_bt.sh build（2026-10-27）；"
                         "nav2 = 伯宇的狗 BT＋真的 Nav2（sim 容器）＋運動學身體（B 模式，2026-11-29，sim 映像要有 Nav2）")
    args = ap.parse_args()
    env = Env(args.config)
    env.executor = args.executor
    env.dog_mode = args.dog
    env.gdb = args.gdb
    env.gz_state_log = args.gz_state_log
    env.node_params = []
    for kv in args.node_param:
        k, sep, v = kv.partition("=")
        if not sep or not k.strip() or not v.strip():
            print(f"--node-param 要寫成 KEY=VALUE：{kv}")
            return 2
        env.node_params.append((k.strip(), v.strip()))
    if args.suite == "group" and args.dogs < 2:
        print("group 要 --dogs 2 以上（CB-4 的地面角色組；docker/.env 的 DOG_COUNT 要夠）")
        return 2
    if args.dogs:
        if args.suite not in ("comm", "loss", "group"):
            print("--dogs 只用在 comm、loss、group（demo 的狗照 --dog）")
            return 2
        env.add_dogs(args.dogs)
    if args.tasks is None:
        args.tasks = 2 * len(env.ids) if env.dogs else 9
    if args.suite == "demo":
        env.apply_world(args.world or env.cfg["demo"]["world"])
    only = {s.strip() for s in args.only.split(",") if s.strip()}

    # 容器沒開時 docker exec 直接失敗，連紀錄檔都不會有（2026-10-24：容器停了 33 小時，只看到「ros_bridge 沒有啟動」）
    need = [env.sim()] + [env.uav(v) for v in env.ids] + (env.dog_containers() if args.suite == "demo" else []) + \
        ([env.cfg["group"]["container"]] if args.suite in ("group", "uav", "demo") else [])
    down = [c for c in dict.fromkeys(need)
            if subprocess.run(["docker", "inspect", "-f", "{{.State.Running}}", c],
                              capture_output=True, text=True).stdout.strip() != "true"]
    if down:
        print(f"容器沒有在跑：{'、'.join(down)}。先在主機執行 docker/start.sh（會照 .env 開 sim、uav1～N、dog1～K、gcs；"
              f"狗的容器數是 .env 的 DOG_COUNT）")
        return 2

    # 已經有在跑的東西時先停下來（避免打斷使用者正在做的事）
    busy = []
    for vid in env.ids:
        for pat in (env.node_pattern(vid), env.cfg["uav"]["stop_pattern"], "onboard_person_sim.py", "_camera_bridge( |$)"):
            if env.running(env.uav(vid), pat):
                busy.append((env.uav(vid), pat))
    for pat in ("bin/px4 -i", "gz[ ]sim", "parameter_bridge", "ros_bridge.py", "fake_dog.py", "fake_nav_body.py", "nav2_up.sh", "nav2_dog.launch", "gz_rtf.sh", "lib/task_manager/tf_throttle",
                "record_cameras.py"):
        if env.running(env.sim(), pat):
            busy.append((env.sim(), pat))
    if args.suite in ("group", "uav", "demo"):   # uav、demo 2026-11-26 起也用 cbba_gcs 的閘道＋event_manager
        for pat in (env.cfg["group"]["gateway_stop_pattern"], env.cfg["group"]["echo_pattern"],
                    env.cfg["group"]["events_stop_pattern"], env.cfg["group"]["vlm_stop_pattern"],
                    env.cfg["pipeline"]["camera_stop_pattern"]):
            if env.running(env.cfg["group"]["container"], pat):
                busy.append((env.cfg["group"]["container"], pat))
    dog = env.cfg.get("dog")
    # nav2_up.sh、Nav2（2026-12-11 起在 dog 容器）也算
    for pat in ((dog["stop_pattern"], dog.get("bt_stop_pattern"), "nav2_up.sh", dog.get("nav2_stop_pattern")) if dog else ()):
        for dc in env.dog_containers():
            if pat and env.running(dc, pat):
                busy.append((dc, pat))
    if args.suite == "demo" and args.dog in ("bt", "nav2") and dog and dog.get("bt_check") and \
            env.exec(env.dog_containers()[0], dog["bt_check"]).returncode != 0:
        print(f"--dog bt：{env.dog_containers()[0]} 還沒編譯伯宇的 task_manager，先在那個容器執行 dog_bt.sh build"
              "（dog_ws 在 repo 裡，所有容器共用，編一次就好）")
        return 2
    if busy and not args.kill_existing:
        print("容器裡已經有在跑的節點（加 --kill-existing 會先關掉）：")
        for c, p in busy:
            print(f"  {c}：{p}")
        return 2
    for c, p in busy:
        if not env.pkill_hard(c, p):
            print(f"  {c}：{p} 關不掉（SIGKILL 也沒用），試試 docker restart {c}")
            return 2
    if busy:
        time.sleep(2)

    out_dir = os.path.join(HERE, "out", time.strftime("%Y%m%d_%H%M%S") + "_" + args.suite)
    os.makedirs(out_dir, exist_ok=True)
    print(f"[itest] {args.suite}：{len(env.uav_ids)} 台" + (f"＋狗 {len(env.dogs)} 隻" if env.dogs else "") +
          f"，輸出 {out_dir}" +
          (f"，BT {args.executor}" if args.suite in ("uav", "demo") else "") +
          ("，cbba_node 參數 " + " ".join(f"{k}={v}" for k, v in env.node_params) if env.node_params else ""))
    run = Run(env, out_dir, with_px4=args.suite in ("uav", "demo"))
    if args.suite == "loss":
        suite = LossSuite(env, run, only, [int(x) for x in args.levels.split(",") if x.strip()],
                          args.trials, args.delay, args.jitter, tasks=args.tasks, fresh=not args.no_restart,
                          via_gateway=args.via_gateway, group_size=args.group_size)
    elif args.suite == "demo":
        seed = args.seed if args.seed is not None else int(time.time()) % 10000
        scenario = None
        if args.scenario:
            path = args.scenario if os.path.exists(args.scenario) else os.path.join(HERE, "scenarios", args.scenario)
            if not os.path.exists(path) and not path.endswith(".json"):
                path += ".json"
            with open(path, encoding="utf-8") as f:
                scenario = json.load(f)
            scenario["_file"] = os.path.basename(path)
        suite = DemoSuite(env, run, only, args.hold, seed,
                          args.speed if args.speed is not None else (getattr(env, "world_speed", None) or 3.0), not args.no_record, args.fire_mode, scenario,
                          args.interactive, args.area, not args.no_patrol)
        suite.headless = args.headless
        suite.no_video = args.no_video
        suite.soak = args.soak
    elif args.suite == "group":
        seed = args.seed if args.seed is not None else int(time.time()) % 10000
        suite = GroupSuite(env, run, only, seed)
    else:
        suite = (CommSuite if args.suite == "comm" else UavSuite)(env, run, only)
    try:
        suite.run_all()
    finally:
        run.quit()
        if getattr(suite, "udp_proc", None) and suite.udp_proc.poll() is None:   # 中途停掉時 udp_sampler 不要留著
            suite.udp_proc.terminate()
        for vid in env.ids:
            env.pkill(env.uav(vid), env.node_pattern(vid))
            if args.suite in ("uav", "demo"):
                env.pkill(env.uav(vid), env.cfg["uav"]["stop_pattern"])
                env.pkill(env.uav(vid), "onboard_person_sim.py")
                env.pkill(env.uav(vid), "_camera_bridge( |$)")      # 2026-12-11 起相機橋接在 uav 容器
                env.pkill(env.uav(vid), "record_cameras.py")
        if args.suite in ("uav", "demo"):
            dog = env.cfg.get("dog")
            if dog:
                for dc in env.dog_containers():
                    env.pkill(dc, dog["stop_pattern"])
                env.pkill(env.sim(), dog["sim_stop_pattern"])
                if dog.get("bt_stop_pattern"):           # --dog bt（2026-10-27）
                    for dc in env.dog_containers():
                        env.pkill(dc, dog["bt_stop_pattern"])
                    env.pkill(env.sim(), dog["bt_sim_stop_pattern"])
                # --dog nav2（2026-11-29）：先停監看的 nav2_up.sh（2026-12-07），不然它看到 Nav2 不見了會整套重開
                # （12/07 第一批：上一輪的 nav2_up.sh 一直留著，下一輪開始時又重開了一套 Nav2）
                # 2026-12-08：nav2_up.sh 收到 SIGTERM 後要幾秒收尾，只送訊號就走時，緊接著的下一輪會看到它還在、拒絕開始
                # → 等它真的結束（pkill_hard：3 s 後還在就 SIGKILL）
                for pat in ("nav2_up.sh", dog.get("nav2_stop_pattern"), dog.get("nav2_node_pattern")):
                    if pat:
                        # 2026-12-11 起 Nav2 在 dog 容器；sim 也清（舊的輪次、nav2exp.sh 留下的）
                        for c in [env.sim()] + list(env.dog_containers()):
                            env.pkill_hard(c, pat, wait=8.0)
            # px4_start 的 stdin（tail -f /dev/null）：不關的話每跑一次留一個（2026-10-13 前用 sleep infinity，
            # 一直累積；而且容器的主程序也是 sleep infinity，不能用它比對）
            for pat in ("bin/px4 -i", "gz[ ]sim", "parameter_bridge", "tail -f /dev/null", "record_cameras.py", "gz_rtf.sh",
                        "lib/task_manager/tf_throttle"):
                env.pkill_hard(env.sim(), pat)
        if args.suite == "group":
            suite.stop_gateway()
        if args.suite in ("uav", "demo") and getattr(suite, "gcs", None):
            suite.gcs.stop()
        if args.suite in ("comm", "loss", "group"):
            for vid in env.ids:
                env.exec(env.uav(vid), "mesh_tc.sh clear")
        if args.suite == "loss" and getattr(suite, "via_gateway", False):
            env.exec(suite.gcs, "mesh_tc.sh clear")
            suite.stop_gateway()
        if args.suite == "demo" and (getattr(suite, "scenario", None) or {}).get("blackout"):
            # 情境檔的 100% 斷網（2026-11-09）：中途停掉時也要恢復，不然下一次測試的網路是斷的
            for c in dict.fromkeys([env.uav(v) for v in env.ids] + env.dog_containers()):
                env.exec(c, "mesh_tc.sh clear")
    title = {"comm": "CBBA 之間的通訊", "uav": "UAV 整串", "loss": "弱網量測（掉包梯度）",
             "demo": "展示（Gazebo＋GIF）", "group": "角色組（CB-4）"}[args.suite]
    rc = 1 if suite.res.write(out_dir, f"整合測試：{title}") else 0
    if args.suite == "group" and not args.no_record:
        # 2026-11-23：影片放在報告之後（四個場景約 8 分鐘的模擬要畫幾千格，很久）；--no-record 不畫
        segs = suite.plan.get("segments") or []
        dur = (segs[-1].get("t1", time.time()) - segs[0]["t0"]) if segs else 0
        print(f"報告已寫好。畫 group.mp4（模擬 {dur:.0f} s，約 {dur * 10:.0f} 格，要一段時間；Ctrl+C 不影響報告，"
              f"之後可以用 docker/itest/README.md 的 animate_group 指令補畫）…", flush=True)
        try:
            suite.animate()
            print(f"影片：{os.path.join(out_dir, 'group.mp4')}")
        except KeyboardInterrupt:
            print("影片中斷（報告已寫好）")
    return rc


if __name__ == "__main__":
    sys.exit(main())
