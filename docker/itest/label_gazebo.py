#!/usr/bin/env python3
"""在 Gazebo 俯瞰錄影（gazebo.mp4）上加標籤（2026-11-05）→ gazebo_labeled.mp4。

  python3 docker/itest/label_gazebo.py docker/itest/out/<時間>_demo

伺服器端的錄影鏡頭畫不出文字，yard 的鏡頭又在 300 m 高（1 px 約 0.11 m，無人機只有幾個 px），所以錄完再加：
  - 無人機 uav1～N、狗 dog1～N（依機號排序，和 2D 動畫一樣）：黑色圓圈＋白底黑字的名字（2026-11-05 使用者：不需要太多顏色，
    畫面上的顏色只留給任務）
  - 任務：G 固定巡檢（綠）、M 人工指派（藍）、T 插入任務（黃）、F 火警（紅），和 Gazebo 的地面標記同色；做完的標籤拿掉
    （2026-11-07 使用者：itest 在做完時刪掉 Gazebo 的標記，標籤跟著消失；原本變灰、打勾）
  - 誰接了哪個任務：只在字幕（「uav1 ← G2」）；連線 2026-11-05 拿掉（使用者：畫面太亂）
  - 左上角時間（模擬時間，從錄影開始起算）和事件字幕（時間下方）、右上角圖例
鏡頭照 docker/gz/gen_patrol_site.py 的 OVERVIEW_POSE／OVERVIEW_FOV（只支援正上方往下看：yard、demo_site），
地圖座標直接換算成像素（高度 z 的點照透視縮放）。

時間對齊：gazebo.mp4 用模擬時間錄，事件是牆上時間。有 clock 事件（ros_bridge 2026-11-05 起記 /clock）時照
模擬時間換算（模擬快慢會變也對得上）；沒有時用 demo_plan.json 的 record.t0、t1 線性換算（--t0、--t1 可以手動給）。
2026-12-08（使用者：標籤比載具慢很多格）：錄影器收到開始指令後約 3 s 才真的開始錄（12/08 四輪都是影片比 t0～t1 的模擬時間
短 3.0 s），照 t0 對齊時標籤落後 3 s（45 格）。改成對齊**結束**：影片最後一格＝停止指令那一刻（record.t1～t1_stop 的中間），
往前推影片長度就是開頭；印出估到的開始延遲。
2026-12-15 新樣式（使用者）：右上主事件卡（事件、狀態、偵測來源與信心值、每個角色由誰做）＋其他事件的單行佇列（最多共 3 件，
超過顯示「＋N 個事件」）、下方流程列（偵測 → 事件成立 → CBBA 分配 → 執行中 → 完成，只對應主事件）、只畫偵測中的監視器視野、
任務路徑（UAV 藍、狗橘，接任務 → 到達的實際軌跡，結束後淡出）、左上短字幕（到達、開始、完成，4.5 s 淡出）、左下 3 項小圖例；
放大版（--crop）只留主事件卡（縮小 20%）與流程列。事件資料：gcs_incidents.txt（event_manager 的 /gcs/incidents）。
--frames 秒,秒…：只輸出那幾格的 PNG，檢查版面用。
要主機的 ffmpeg、Pillow、PyYAML 和中文字型（Noto Sans CJK；沒有時用預設字型，中文會變方塊）。
"""
import argparse
import bisect
import importlib.util
import json
import math
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dog_patrol  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))

# 顏色：任務同 Gazebo 的地面標記；載具一律黑白（2026-11-05）
TASK_COLORS = {"G": "#1ab233", "M": "#2666e6", "T": "#f2bf0d", "F": "#d91a14", "P": "#8e44ad",   # P：狗的巡檢點
               "I": "#7a0000",   # I：入侵者（Gazebo 的紅色直立方塊，2026-11-30）
               "W": "#56708a", "S": "#1f6fe0"}   # W：路人（灰藍）；S：情境字幕（2026-12-08）
ZONE_COLOR = "#e06666"           # 禁狗區（Gazebo 的半透明紅色地面，zone_overlay.py）
NOFLY_COLOR = "#4a7ff0"          # 禁飛區（藍色，2026-12-08）
INK, PAPER = "#111111", "#ffffff"
FONT_FILES = ["/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
              "/usr/share/fonts/noto-cjk/NotoSansCJK-Bold.ttc"]


def font(size):
    for f in FONT_FILES:
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


def camera(world):
    """gen_patrol_site.py 的俯瞰鏡頭：(cx, cy, 高度, 水平視角)；不是正上方往下看時回傳 None"""
    spec = importlib.util.spec_from_file_location("gen_patrol_site", os.path.join(REPO, "docker", "gz", "gen_patrol_site.py"))
    g = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(g)
    pose = g.OVERVIEW_POSE.get(world)
    fov = g.OVERVIEW_FOV.get(world, 1.05)
    if not pose:
        # 其他場景（2026-12-14，8F：docker/gz/gen_pgm_world.py 產生的）：直接讀世界檔的 overview_camera
        import re
        try:
            sdf = open(os.path.join(REPO, "docker", "gz", "worlds", f"{world}.sdf"), encoding="utf-8").read()
        except OSError:
            return None
        m = re.search(r'<model name="overview_camera">.*?<pose>([^<]+)</pose>.*?<horizontal_fov>([^<]+)</horizontal_fov>', sdf, re.S)
        if not m:
            return None
        pose, fov = m.group(1), float(m.group(2))
    x, y, z, _, pitch, yaw = (float(v) for v in pose.split())
    if abs(pitch - math.pi / 2) > 0.01 or abs(yaw - math.pi / 2) > 0.01:
        return None
    return x, y, z, fov


def probe(path):
    out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                          "stream=width,height,r_frame_rate:format=duration", "-of", "json", path],
                         capture_output=True, text=True, check=True).stdout
    j = json.loads(out)
    s = j["streams"][0]
    num, den = (int(v) for v in s["r_frame_rate"].split("/"))
    return s["width"], s["height"], num / den, float(j["format"]["duration"])


class Track:
    """一台載具的位置：牆上時間 → (x, y, z)，中間線性內插"""

    def __init__(self):
        self.t, self.p = [], []

    def add(self, t, p):
        self.t.append(t)
        self.p.append(p)

    def at(self, t):
        if not self.t or t < self.t[0] - 1.0:
            return None
        i = bisect.bisect_right(self.t, t)
        if i == 0:
            return self.p[0]
        if i >= len(self.t):
            return self.p[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        return tuple(u + (v - u) * a for u, v in zip(self.p[i - 1], self.p[i]))

    def segment(self, t0, t1, max_pts=300):
        """t0～t1 之間的位置（畫路徑用；點太多時抽樣），最後一點是 t1 的內插位置"""
        i0, i1 = bisect.bisect_left(self.t, t0), bisect.bisect_right(self.t, t1)
        step = max(1, (i1 - i0) // max_pts)
        pts = self.p[i0:i1:step]
        end = self.at(t1)
        return pts + [end] if end is not None else pts


def load(out_dir):
    plan = json.load(open(os.path.join(out_dir, "demo_plan.json"), encoding="utf-8"))
    events = [json.loads(l) for l in open(os.path.join(out_dir, "events.jsonl"), encoding="utf-8") if l.strip()]
    events.sort(key=lambda e: e["t"])
    return plan, events


def build(plan, events, out_dir):
    """事件 → 載具軌跡、任務（出現、完成）、誰在做哪個任務、字幕"""
    uavs, dogs, clock = {}, {}, []
    for e in events:
        if e["kind"] == "pos":
            uavs.setdefault(e["uav"], Track()).add(e["t"], (e["x"], e["y"], e.get("z", 0.0)))
        elif e["kind"] == "dog":
            dogs.setdefault(e["dog"], Track()).add(e["t"], (e["x"], e["y"], 0.0))
        elif e["kind"] == "clock":
            clock.append((e["t"], e["sim"]))
    dog_name = {d: f"dog{i + 1}" for i, d in enumerate(sorted(dogs))}

    closed = {}                                   # task_id → 第一台確認結束的時刻
    for e in events:
        if e["kind"] == "closed":
            closed.setdefault(e["msg"].get("task_id"), e["t"])

    tasks, by_id = [], {}                         # 每個任務：label、kind、x、y、z、t（出現）、done（完成）
    for p in plan.get("patrol", []):
        name = p.get("point", "")
        # 場景的固定點（G1～G3）是 G；2026-11-05 有一版 itest 把情境檔的 G 也記成 kind T，照名稱修正
        kind = "G" if name.startswith("G") else (p.get("kind") or (name[:1] if name[:1] in "MT" else "T"))
        t = dict(label=name, kind=kind, x=p["x"], y=p["y"], z=p.get("z", 0.0) or 0.0, t=p.get("t", plan.get("t0", 0.0)),
                 done=closed.get(p.get("task_id")), where=p.get("where", ""))
        tasks.append(t)
        by_id[p.get("task_id")] = t
    for m in plan.get("manual") or []:
        if m.get("clear") or not m.get("ok", True):
            continue
        tasks.append(dict(label=m.get("label") or m.get("name", "M"), kind="M", x=m["x"], y=m["y"], z=m.get("z", 0.0) or 0.0, t=m["t"],
                          done=m.get("finished_t"), where=m.get("where", ""), uav=m.get("target")))
    # 狗的日常巡檢點（2026-11-07，demo_plan.json 的 dog[].patrol：A1～、B1～、C1～）：一開始就在；做完（雲台檢查完、
    # 往下一點走）拿掉，下一圈再出發去它時再出現（和 itest 刪掉、重新生成 Gazebo 標記同一套判斷，dog_patrol.py）
    for u in plan.get("dog") or []:
        pts = u.get("patrol") or []
        log = os.path.join(out_dir, f"dog_bt_{u['ns']}.log")
        ivs = dog_patrol.done_intervals(dog_patrol.parse(open(log, encoding="utf-8", errors="replace")),
                                        [q["name"] for q in pts]) if os.path.exists(log) else {}
        for q in pts:
            tasks.append(dict(label=q["name"], kind="P", x=q["x"], y=q["y"], z=0.0, t=float("-inf"), done=None, where="",
                              done_ivs=ivs.get(q["name"], [])))
    # 無人機的例行巡邏點（2026-11-30，照狗）：一開始就在；無人機離開它、前往下一點時拿掉，再前往它時出現
    # （和 itest 刪掉、重新生成 Gazebo 綠色標記同一套：ros_bridge 記的 patrol 事件）
    routine = {q["name"]: q for q in plan.get("routine") or []}
    hide = {n: [] for n in routine}
    last = {}
    for e in events:
        if e["kind"] != "patrol" or not isinstance(e.get("uav"), int) or e["uav"] >= 50:
            continue
        pt, prev = e.get("point") or "", last.get(e["uav"], "")
        if not pt or pt == prev:
            continue
        if prev in hide:
            hide[prev].append([e["t"], None])
        if pt in hide and hide[pt] and hide[pt][-1][1] is None:
            hide[pt][-1][1] = e["t"]
        last[e["uav"]] = pt
    for name, q in routine.items():
        tasks.append(dict(label=name, kind="G", x=q["x"], y=q["y"], z=0.0, t=float("-inf"), done=None, where="",
                          done_ivs=hide[name]))
    # 值班的巡檢需求（2026-11-30）：提出時出現、事件結案後消失
    for r in plan.get("requests") or []:
        tasks.append(dict(label=r["name"], kind="T", x=r["x"], y=r["y"], z=0.0, t=r["t"], done=r.get("resolved_t"),
                          where=r.get("where", ""), request=True))
    fires = sorted((f for f in plan.get("fires", []) if "x" in f and f.get("spawned")), key=lambda f: f["spawned"])
    for i, f in enumerate(fires):
        t = dict(label=f"F{i + 1}", kind="F", x=f["x"], y=f["y"], z=f.get("z", 0.0) or 0.0, t=f["spawned"],
                 done=f.get("handled_t") or closed.get(f.get("ground_task")), where=f.get("where", ""), fire=f)
        tasks.append(t)
        if f.get("ground_task"):
            by_id[f["ground_task"]] = t

    # 誰在做哪個任務：(t, 載具名稱, task 或 None)
    doing = []
    for e in events:
        if e["kind"] == "assigned":
            doing.append((e["t"], f"uav{e['uav']}", by_id.get(e["msg"].get("task_id"))))
        elif e["kind"] == "dog_assigned":
            doing.append((e["t"], dog_name.get(e["dog"], f"dog{e['dog']}"), by_id.get(e["msg"].get("task_id"))))

    # 字幕
    subs = []
    seen = set()
    for t_, who, task in doing:
        if task and (who, task["label"]) not in seen:
            seen.add((who, task["label"]))
            subs.append((t_, f"{who} ← {task['label']}", task["kind"]))
    for e in events:
        if e["kind"] == "result" and e["msg"].get("success") and e["msg"].get("task_id") in by_id:
            task = by_id[e["msg"]["task_id"]]
            subs.append((e["t"], f"uav{e['uav']} 完成 {task['label']}", task["kind"]))
    for task in tasks:
        where = f"（{task['where']}）" if task.get("where") else ""
        if task["kind"] == "M":
            subs.append((task["t"], f"人工指派 {task['label']} → {task.get('uav', '')}{where}", "M"))
        elif task["kind"] == "T":
            subs.append((task["t"], (f"巡檢需求 {task['label']}" if task.get("request") else f"插入任務 {task['label']}") +
                         where, "T"))
            if task.get("request") and task["done"]:
                subs.append((task["done"], f"巡檢需求 {task['label']} 完成", "T"))
        elif task["kind"] == "F":
            subs.append((task["t"], f"起火 {task['label']}{where}", "F"))
            f = task["fire"]
            if f.get("reported_t"):
                who = f.get("reported_by", "?")
                who = who if isinstance(who, str) else f"uav{who}"     # 狗的模擬偵測（2026-11-05）是 "dogN"
                subs.append((f["reported_t"], f"{who} 發現 {task['label']} → 地面任務", "F"))
            if task["done"]:
                subs.append((task["done"], f"{task['label']} 處理完", "F"))
    for q in plan.get("intruders") or []:      # 入侵者（2026-11-30）；路人（bystander）不是入侵者（2026-12-08）
        if q.get("log"):
            subs.append((q["log"][0][0], f"{'路人' if q.get('bystander') else '入侵者'} {q['name']} 出現", "W" if q.get("bystander") else "I"))
    # 情境的關鍵時刻（2026-12-08，itest 的 build_story：分不出目標、鎖定、交接、返航、略過空中角色、繞禁飛區、狗等 gate…）
    for it in plan.get("story") or []:
        subs.append((it["t"], it["zh"], "S"))
    subs.sort(key=lambda s: s[0])
    return uavs, dogs, dog_name, clock, tasks, doing, subs


def wall_clock(plan, clock, duration, t0_arg, t1_arg):
    """影片時間（s）→ 牆上時間"""
    rec = plan.get("record") or {}
    t0 = t0_arg or rec.get("t0")
    t1 = t1_arg or rec.get("t1")
    if t0 is None:
        sys.exit("demo_plan.json 沒有錄影的開始時間（record.t0；2026-11-05 以前的輸出）：用 --t0、--t1 給牆上時間")
    if len(clock) >= 2:
        ts, sims = [c[0] for c in clock], [c[1] for c in clock]

        def sim_at(t):
            i = min(max(bisect.bisect_right(ts, t), 1), len(ts) - 1)
            a = (t - ts[i - 1]) / (ts[i] - ts[i - 1]) if ts[i] > ts[i - 1] else 0.0
            return sims[i - 1] + (sims[i] - sims[i - 1]) * a
        # 對齊結束（2026-12-08）：停止指令送出（t1）到回覆（t1_stop）之間停的；沒有 t1_stop 時用 t1
        t_end = t1 if t1 is not None else ts[-1]
        if rec.get("t1_stop") and t1_arg is None:
            t_end = 0.5 * (t_end + rec["t1_stop"])
        sim0 = sim_at(t_end) - duration
        print(f"錄影開始比指令晚 {sim0 - sim_at(t0):.2f} s（模擬時間；照結束對齊）")

        def wall(tv):
            target = sim0 + tv
            i = min(max(bisect.bisect_right(sims, target), 1), len(sims) - 1)
            a = (target - sims[i - 1]) / (sims[i] - sims[i - 1]) if sims[i] > sims[i - 1] else 0.0
            return ts[i - 1] + (ts[i] - ts[i - 1]) * a
        return wall, t0, "模擬時鐘"
    if t1 is None:
        sys.exit("沒有 clock 事件，也沒有錄影的結束時間（record.t1）：用 --t1 給")
    return (lambda tv: t0 + tv * (t1 - t0) / duration), t0, "線性（沒有 clock 事件）"


def draw_tag(d, xy, text, fill, fnt, fg=PAPER, anchor="mb", border=None):
    """名字的小方框：xy 是框的下緣中點（anchor mb）或上緣中點（mt）"""
    x, y = xy
    l, t, r, b = d.textbbox((0, 0), text, font=fnt)
    w, h = r - l + 8, b - t + 4
    top = y - h if anchor == "mb" else y
    d.rounded_rectangle([x - w / 2, top, x + w / 2, top + h], radius=3, fill=fill, outline=border, width=1 if border else 0)
    d.text((x - (r - l) / 2 - l, top + 2 - t), text, font=fnt, fill=fg)


# === 2026-12-15 新樣式（使用者）：主事件卡＋事件佇列、流程列、任務路徑、只畫偵測中的視野、短字幕 ===
# 顯示層級（下 → 上）：地圖與 agent → 偵測中的視野／任務路徑 → 主事件卡 → 流程列 → 短字幕。
# 路徑、視野畫在 agent 圖示底下（不然會蓋住載具），資訊層級照上面的順序。
# 8F、yard 同一套規則，位置、大小照畫面高度（720 px 為 1 倍）縮放；放大版（--crop）只留主事件卡（縮小 20%）與流程列。
UAV_PATH, DOG_PATH = "#2563eb", "#f08c00"     # 任務路徑：UAV 藍、狗橘
VIEW = "#22b8cf"                              # 偵測中的攝影機視野、視線（和狗的橘色路徑分開）
TARGET = "#e01b1b"                            # 路徑的目標點

EVENT_ZH = {"perimeter_intrusion": "入侵事件", "fire": "火警", "smoke": "煙霧", "thermal_anomaly": "過熱",
            "left_object": "遺留物", "inspection_request": "巡檢需求", "air_inspection_request": "空中巡檢需求",
            "ground_inspection_request": "地面巡檢需求", "gas_leak": "氣體外洩", "gauge_anomaly": "儀表異常",
            "team_air_inspection_request": "多機空中巡檢", "team_ground_inspection_request": "多狗地面巡檢",
            "zone_patrol": "區域巡查", "unknown": "未知事件"}
ROLE_ZH = {"aerial_overwatch": "空中監看", "front": "現場確認", "rear": "後方包夾", "observer": "觀察",
           "verify": "確認", "ground_fire_verify": "火情確認", "inspector": "巡檢", "team_a": "巡檢 A", "team_b": "巡檢 B",
           "team_c": "巡檢 C", "area_patroller": "區域巡查", "gauge_reader": "儀表判讀", "gas_checker": "氣體檢測",
           "responder": "現場處置"}
ROLE_VERB = {"aerial_overwatch": "監看", "front": "確認", "rear": "包夾", "observer": "觀察", "verify": "確認",
             "ground_fire_verify": "確認火情", "inspector": "巡檢", "area_patroller": "巡查", "gauge_reader": "判讀儀表",
             "gas_checker": "檢測氣體", "responder": "處置"}
STATE_ZH = {"CANDIDATE": "偵測中", "VERIFYING": "驗證中", "CONFIRMED": "已成立", "NEEDS_CHECK": "待確認",
            "LOGGED": "只記錄", "REJECTED": "不成立", "DISPATCHED": "已派遣", "ON_SITE": "到場", "EXECUTING": "執行中",
            "RESOLVED": "已結案", "FALSE_ALARM": "誤報", "ESCALATED": "升級", "MERGED": "已合併", "EXPIRED": "過期",
            "AWAITING_REVIEW": "等值班確認"}
STATE_COLOR = {"CANDIDATE": "#8a8f98", "VERIFYING": "#8a8f98", "DISPATCHED": "#2563eb", "ON_SITE": "#0e9f6e",
               "EXECUTING": "#f08c00", "AWAITING_REVIEW": "#7c5cd6", "RESOLVED": "#0e9f6e", "FALSE_ALARM": "#8a8f98",
               "ESCALATED": "#e01b1b", "MERGED": "#8a8f98", "EXPIRED": "#8a8f98"}
TERMINAL = {"AWAITING_REVIEW": "等值班確認", "RESOLVED": "結案", "FALSE_ALARM": "誤報", "MERGED": "已合併",
            "EXPIRED": "過期", "REJECTED": "不成立", "LOGGED": "只記錄"}
PRE = {"CANDIDATE", "VERIFYING"}
BUSY = {"ASSIGNED", "ACTIVE", "ARRIVED", "EXECUTING", "DONE"}
LINGER, FADE_IN, FADE_OUT = 6.0, 0.6, 1.5      # 事件結束（結案、等值班…）後停幾秒再淡出
SUB_SHOW, SUB_FADE, SUB_MAX = 4.5, 1.0, 3      # 短字幕：4.5 s 後消失（最後 1 s 淡出），最多 3 行
PATH_FADE = 3.0                                # 任務結束後路徑淡出
VIEW_HOLD, VIEW_FADE = 1.0, 1.0                # 監視器最後一次偵測後再留 1 s、1 s 淡出


def agent_label(who):
    """uav1 → UAV1、dog3 → Dog3"""
    if who.startswith("uav"):
        return "UAV" + who[3:]
    if who.startswith("dog"):
        return "Dog" + who[3:]
    return who


def pretty(text):
    import re
    text = re.sub(r"(?<![A-Za-z0-9_])uav(\d+)", r"UAV\1", text)
    return re.sub(r"(?<![A-Za-z0-9_])dog(\d+)", r"Dog\1", text)


def rgba(color, a):
    """#rrggbb ＋ 不透明度 0～1 → (r, g, b, a)"""
    c = color.lstrip("#")
    return int(c[0:2], 16), int(c[2:4], 16), int(c[4:6], 16), max(0, min(255, int(round(255 * a))))


def event_priorities():
    try:
        import yaml
        y = yaml.safe_load(open(os.path.join(REPO, "registry", "event_types.yaml"), encoding="utf-8")) or {}
        return {k: int(str(v.get("priority", "P3"))[1:]) for k, v in (y.get("event_types") or {}).items()}
    except (OSError, ValueError, AttributeError):
        return {}


def load_incidents(out_dir):
    """gcs_incidents.txt（event_manager 的 /gcs/incidents，ros2 topic echo 的 YAML）→ {event_id: [快照…]}"""
    path = os.path.join(out_dir, "gcs_incidents.txt")
    if not os.path.exists(path):
        return {}
    import yaml
    loader = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
    snaps = {}
    for doc in yaml.load_all(open(path, encoding="utf-8", errors="replace"), Loader=loader):
        if not isinstance(doc, dict) or "event_id" not in doc:
            continue
        st = doc.get("stamp") or {}
        snaps.setdefault(doc["event_id"], []).append(dict(
            t=st.get("sec", 0) + st.get("nanosec", 0) * 1e-9, state=doc.get("state", ""), type=doc.get("event_type", ""),
            roles=list(doc.get("roles") or []), rs=list(doc.get("role_states") or []),
            tids=[int(x) for x in doc.get("task_ids") or []], sources=list(doc.get("sources") or []),
            conf=float(doc.get("confidence") or 0.0)))
    for v in snaps.values():
        v.sort(key=lambda s: s["t"])
    return snaps


def load_assignments(events, dog_name, tracks):
    """派遣（assigned、dog_assigned）→ 每台接任務的區間 {who, tid, t0, t1, targets, arrive}；同一個任務改版只換目標"""
    closed = {}
    for e in events:
        if e["kind"] == "closed":
            closed.setdefault(int(e["msg"].get("task_id") or 0), e["t"])
    ivs, cur = [], {}
    for e in events:
        if e["kind"] == "assigned":
            who = f"uav{e['uav']}"
        elif e["kind"] == "dog_assigned":
            who = dog_name.get(e["dog"], f"dog{e['dog']}")
        else:
            continue
        m = e["msg"]
        tid, pos = int(m.get("task_id") or 0), m.get("position") or {}
        xy = (float(pos.get("x", 0.0)), float(pos.get("y", 0.0)))
        c = cur.get(who)
        if c and tid and c["tid"] == tid:
            c["targets"].append((e["t"], xy))
            continue
        if c:
            c["t1"] = e["t"]
            cur.pop(who)
        if tid:
            c = dict(who=who, tid=tid, t0=e["t"], t1=None, targets=[(e["t"], xy)], arrive=None)
            ivs.append(c)
            cur[who] = c
    for c in ivs:
        tc = closed.get(c["tid"])
        if tc is not None and tc >= c["t0"] and (c["t1"] is None or tc < c["t1"]):
            c["t1"] = tc
        # 到達：水平離（當時的）目標 UAV 2.5 m、狗 2.0 m 內（狗站開拍照時離目標點 ≤ standoff，目標點就是站位）
        tr = tracks.get(c["who"])
        if tr is None:
            continue
        lim = 2.5 if c["who"].startswith("uav") else 2.0
        i0 = bisect.bisect_left(tr.t, c["t0"])
        i1 = bisect.bisect_right(tr.t, c["t1"] if c["t1"] is not None else float("inf"))
        for i in range(i0, i1):
            tx, ty = target_at(c, tr.t[i])
            if math.hypot(tr.p[i][0] - tx, tr.p[i][1] - ty) <= lim:
                c["arrive"] = tr.t[i]
                break
    return ivs


def target_at(iv, t):
    xy = iv["targets"][0][1]
    for tt, p in iv["targets"]:
        if tt <= t:
            xy = p
    return xy


class Incident:
    """一個事件的時間軸：卡片、流程列、字幕都從這裡取"""

    def __init__(self, eid, snaps, prio, by_tid):
        self.eid, self.snaps, self.prio, self.by_tid = eid, snaps, prio, by_tid
        self.ts = [s["t"] for s in snaps]
        self.type = snaps[-1]["type"]
        self.t_det = snaps[0]["t"]
        self.t_conf = next((s["t"] for s in snaps if s["state"] not in PRE), None)
        end = next((s for s in snaps if s["state"] in TERMINAL), None)
        self.t_end, self.final = (end["t"], end["state"]) if end else (None, None)
        t_rs = next((s["t"] for s in snaps if any(r in BUSY for r in s["rs"])), None)
        t_iv = min((iv["t0"] for s in snaps for tid in s["tids"] if tid for iv in by_tid.get(tid, [])), default=None)
        self.t_assign = min((x for x in (t_rs, t_iv) if x is not None), default=None)
        self.t_exec = next((s["t"] for s in snaps if s["state"] in ("ON_SITE", "EXECUTING") or
                            any(r in ("ARRIVED", "EXECUTING") for r in s["rs"])), None)
        # UAV 的空中角色到了不回報 ARRIVED（一直 ACTIVE）：照位置算的到達也算「執行中」
        t_arr = min((iv["arrive"] for s in snaps for tid in s["tids"] if tid for iv in by_tid.get(tid, [])
                     if iv["arrive"] is not None), default=None)
        if t_arr is not None and (self.t_exec is None or t_arr < self.t_exec):
            self.t_exec = t_arr

    def at(self, t):
        i = bisect.bisect_right(self.ts, t)
        return self.snaps[max(0, i - 1)]

    def alpha(self, t):
        if t < self.t_det:
            return 0.0
        a = min(1.0, (t - self.t_det) / FADE_IN)
        if self.t_end is not None and t > self.t_end + LINGER:
            a = min(a, 1.0 - (t - self.t_end - LINGER) / FADE_OUT)
        return max(0.0, a)

    def is_open(self, t):
        return self.t_end is None or t < self.t_end

    def iv_of(self, tid, t):
        """這個角色任務在 t 時是誰在做（做完後仍是最後那台）"""
        best = None
        for iv in self.by_tid.get(tid, []):
            if iv["t0"] <= t + 0.5:
                best = iv
        return best

    def role_rows(self, t):
        s = self.at(t)
        rows = []
        for i, role in enumerate(s["roles"]):
            rs = s["rs"][i] if i < len(s["rs"]) else ""
            tid = s["tids"][i] if i < len(s["tids"]) else 0
            iv = self.iv_of(tid, t) if tid else None
            who = iv["who"] if iv and rs in BUSY | {"FAILED"} else ""
            verb = ROLE_VERB.get(role, "執行")
            st = {"PLANNED": "待分配", "ASSIGNED": "已分配", "ACTIVE": "前往中", "ARRIVED": "已到場",
                  "EXECUTING": f"{verb}中", "DONE": "完成", "FAILED": "失敗", "CANCELLED": "取消", "SKIPPED": "略過"}.get(rs, rs)
            if rs == "ACTIVE" and iv and iv["arrive"] is not None and iv["arrive"] <= t:
                st = f"{verb}中"
            rows.append((agent_label(who) if who else "—", ROLE_ZH.get(role, role), st, who[:3], rs))
        return rows

    def steps(self, t):
        names = ["偵測", "事件成立", "CBBA 分配", "執行中", TERMINAL.get(self.final, "完成") if self.final else "完成"]
        times = [self.t_det, self.t_conf, self.t_assign, self.t_exec, self.t_end]
        done = [x is not None and x <= t for x in times]
        for i in range(len(done) - 2, -1, -1):      # 後面的到了，前面沒記到的也算過了
            done[i] = done[i] or done[i + 1]
        return names, done


def source_zh(src, ns_dog):
    """person_yolo_v1:cam4 → cam4；…:robot_camera:v60_2/front_cam → Dog3 前方相機；apriltag_fire:uav3/down_cam → UAV3 下視相機"""
    rest = src.split(":", 1)[1] if ":" in src else src
    if rest.startswith("robot_camera:"):
        rest = rest[len("robot_camera:"):]
    if rest == "operator":
        return "值班"
    if "/" in rest:
        ns, cam = rest.split("/", 1)
        who = agent_label(ns) if ns.startswith("uav") else agent_label(ns_dog.get(ns, ns))
        return f"{who} " + {"down_cam": "下視相機", "front_cam": "前方相機"}.get(cam, cam)
    return rest


def build_hud_subs(plan, incs, ivs, ns_dog):
    """短字幕（剛剛發生什麼）：到達、開始、完成、失敗、情境的關鍵時刻；不重複事件卡已有的事件名稱、信心值、分配結果"""
    subs = []
    for q in plan.get("intruders") or []:
        if q.get("log"):
            subs.append((q["log"][0][0], f"{'路人' if q.get('bystander') else '入侵者'} {q['name']} 出現"))
    for i, f in enumerate(sorted((f for f in plan.get("fires", []) if "x" in f and f.get("spawned")),
                                 key=lambda f: f["spawned"])):
        subs.append((f["spawned"], f"起火 F{i + 1}"))
    for m in plan.get("manual") or []:
        if not m.get("clear") and m.get("ok", True):
            subs.append((m["t"], f"人工指派 {m.get('label') or m.get('name', 'M')} → {agent_label(str(m.get('target', '')))}"))
    for r in plan.get("requests") or []:
        subs.append((r["t"], f"值班提出巡檢需求 {r['name']}"))
    for it in plan.get("story") or []:
        zh = it["zh"]
        if zh.startswith("ev_") and "派遣" in zh:       # 事件卡、流程列已經有
            continue
        if zh.endswith("繞過禁飛區 牆"):                 # 8F 繞牆是例行的（每圈都有）
            continue
        if "繞過禁飛區" in zh:       # 例行巡邏時每圈都繞：只留執行 CBBA 任務途中的
            who = zh.split(" ", 1)[0]
            if not any(iv["who"] == who and iv["t0"] <= it["t"] <= (iv["t1"] or float("inf")) for iv in ivs):
                continue
        subs.append((it["t"], pretty(zh)))
    # 角色的變化（event_manager 的 role_states）；UAV 的到達照位置（空中角色不回報 ARRIVED）
    for inc in incs:
        seen = {}            # 角色 → 出現過的狀態（event_manager 的角色狀態偶爾來回跳：同一個狀態只說一次）
        for s in inc.snaps:
            for i, role in enumerate(s["roles"]):
                rs = s["rs"][i] if i < len(s["rs"]) else ""
                got = seen.setdefault(role, set())
                if rs in got:
                    continue
                got.add(rs)
                tid = s["tids"][i] if i < len(s["tids"]) else 0
                iv = inc.iv_of(tid, s["t"]) if tid else None
                who = agent_label(iv["who"]) if iv else ""
                uav = bool(iv) and iv["who"].startswith("uav")
                verb, rz = ROLE_VERB.get(role, "執行"), ROLE_ZH.get(role, role)
                if rs == "ARRIVED" and who and not uav:
                    subs.append((s["t"], f"{who} 到達現場"))
                elif rs == "EXECUTING" and who and not uav:
                    subs.append((s["t"], f"{who} 開始{verb}" if "ARRIVED" in got else f"{who} 到達現場、開始{verb}"))
                elif rs == "DONE" and who:
                    # 沒到過現場就結束（例如必要角色做完，optional 的空中角色被收掉）：不說「完成」
                    subs.append((s["t"], f"{who} 結束{rz}（未到達）" if iv["arrive"] is None and not
                                 ({"ARRIVED", "EXECUTING"} & got) else f"{who} 完成{rz}"))
                elif rs == "FAILED" and who:
                    subs.append((s["t"], f"{who} {rz}失敗"))
                elif rs == "SKIPPED":
                    subs.append((s["t"], f"{rz}略過（沒有可用的載具）"))
    roles_of = {}
    for inc in incs:
        for s in inc.snaps:
            for i, tid in enumerate(s["tids"]):
                if tid and i < len(s["roles"]):
                    roles_of[tid] = s["roles"][i]
    for iv in ivs:
        if iv["who"].startswith("uav") and iv["arrive"] is not None:
            role = roles_of.get(iv["tid"])
            subs.append((iv["arrive"], f"{agent_label(iv['who'])} 到達上空、開始{ROLE_VERB.get(role, '執行')}"
                         if role else f"{agent_label(iv['who'])} 到達任務點"))
    subs.sort(key=lambda x: x[0])
    out, last = [], {}
    for t, text in subs:
        if t - last.get(text, -1e9) > 2.0:
            out.append((t, text))
        last[text] = t
    return out


class WallMap:
    """場地的牆（Nav2 的 map.yaml＋pgm；8F 有、yard 沒有）：畫面上的視野、虛線要被牆擋（2026-12-15）。
    規則同 fixed_camera.py 的 WallMap（偵測就是照它算牆會擋）；那支會載入 rclpy，主機上不能 import，所以這裡另寫一份"""

    def __init__(self, path):
        import yaml
        meta = yaml.safe_load(open(path, encoding="utf-8"))
        data = open(os.path.join(os.path.dirname(path), meta["image"]), "rb").read()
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
        self.w, self.h = int(fields[1]), int(fields[2])
        self.px = data[pos + 1:pos + 1 + self.w * self.h]
        self.limit = int(255 * (1 - float(meta.get("occupied_thresh", 0.65))))
        self.res = float(meta["resolution"])
        self.ox, self.oy = (float(v) for v in meta["origin"][:2])

    def wall(self, x, y):
        c = int((x - self.ox) / self.res)
        r = self.h - 1 - int((y - self.oy) / self.res)
        return 0 <= r < self.h and 0 <= c < self.w and self.px[r * self.w + c] <= self.limit

    def blocked(self, x0, y0, x1, y1, skip0=0.4, skip1=0.2):
        d = math.hypot(x1 - x0, y1 - y0)
        t = skip0
        while t < d - skip1:
            if self.wall(x0 + (x1 - x0) * t / d, y0 + (y1 - y0) * t / d):
                return True
            t += self.res / 2.0
        return False

    def reach(self, x, y, ang, radius, skip0=0.4):
        """從 (x, y) 往 ang（rad）看出去，碰到牆前能看多遠（最多 radius）"""
        ux, uy = math.cos(ang), math.sin(ang)
        t = skip0
        while t < radius:
            if self.wall(x + ux * t, y + uy * t):
                return t
            t += self.res
        return radius


def view_polygon(walls, x, y, yaw_deg, fov_deg, radius, step_deg=1.0):
    """扇形視野被牆擋掉之後的多邊形（地圖座標）：從視野一邊到另一邊每 step_deg 一條射線"""
    n = max(2, int(fov_deg / step_deg) + 1)
    pts = [(x, y)] if fov_deg < 359.0 else []
    for i in range(n):
        a = math.radians(yaw_deg - fov_deg / 2 + fov_deg * i / (n - 1))
        r = walls.reach(x, y, a, radius)
        pts.append((x + r * math.cos(a), y + r * math.sin(a)))
    return pts


def blit(im, layer, xy, a):
    """把 RGBA 小圖照不透明度 a 貼到 RGB 影格上"""
    if a <= 0.0:
        return
    if a < 1.0:
        layer = layer.copy()
        layer.putalpha(layer.getchannel("A").point(lambda v: int(v * a)))
    im.paste(layer, (int(xy[0]), int(xy[1])), layer)


def text_w(d, text, fnt):
    l, _, r, _ = d.textbbox((0, 0), text, font=fnt)
    return r - l


def render_card(title, badge, badge_color, src_line, rows, accent, sc):
    """主事件卡：標題＋狀態、偵測來源與信心值、每個角色（agent、角色、狀態）"""
    w, pad = int(340 * sc), int(12 * sc)
    ft, fb, fs = font(int(17 * sc)), font(int(13 * sc)), font(int(12 * sc))
    lh = int(22 * sc)
    h = pad + int(26 * sc) + lh + int(9 * sc) + lh * max(1, len(rows)) + pad - int(4 * sc)
    img = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    r = int(8 * sc)
    d.rounded_rectangle([0, 0, w - 1, h - 1], radius=r, fill=(17, 20, 26, 222))
    d.rounded_rectangle([0, 0, int(6 * sc), h - 1], radius=int(3 * sc), fill=accent)
    x0 = pad + int(4 * sc)
    d.text((x0, pad - int(3 * sc)), title, font=ft, fill=PAPER)
    bw = text_w(d, badge, fs) + int(14 * sc)
    d.rounded_rectangle([w - pad - bw, pad - int(1 * sc), w - pad, pad + int(20 * sc)], radius=int(10 * sc), fill=badge_color)
    d.text((w - pad - bw + int(7 * sc), pad + int(1 * sc)), badge, font=fs, fill=PAPER)
    y = pad + int(28 * sc)
    d.text((x0, y), src_line, font=fs, fill="#c9d1db")
    y += lh + int(2 * sc)
    d.line([x0, y - int(4 * sc), w - pad, y - int(4 * sc)], fill=(255, 255, 255, 50), width=1)
    if not rows:
        d.text((x0, y), "規劃中…", font=fb, fill="#c9d1db")
    for who, rz, st, kind, rs in rows:
        col = UAV_PATH if kind == "uav" else DOG_PATH if kind == "dog" else "#8a8f98"
        cy = y + lh // 2 - int(2 * sc)
        d.ellipse([x0, cy - int(4 * sc), x0 + int(8 * sc), cy + int(4 * sc)], fill=col)
        d.text((x0 + int(14 * sc), y), who, font=fb, fill=PAPER)
        d.text((x0 + int(74 * sc), y), rz, font=fb, fill="#e6e9ee")
        stc = "#5fd38d" if rs == "DONE" else "#ff7b72" if rs == "FAILED" else "#ffd479" if rs in ("ACTIVE", "ASSIGNED") \
            else "#8a8f98" if rs in ("PLANNED", "SKIPPED", "CANCELLED") else "#7fd8e6"
        d.text((w - pad - text_w(d, st, fb), y), st, font=fb, fill=stc)
        y += lh
    return img


def render_line(text, accent, sc, w=None):
    """事件佇列的單行卡片（事件名稱｜agent｜狀態），或「＋N 個事件」"""
    fb = font(int(12 * sc))
    w = w or int(340 * sc)
    h = int(26 * sc)
    img = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([0, 0, w - 1, h - 1], radius=int(6 * sc), fill=(17, 20, 26, 200))
    if accent:
        d.rounded_rectangle([0, 0, int(5 * sc), h - 1], radius=int(3 * sc), fill=accent)
    d.text((int(12 * sc), int(5 * sc)), text, font=fb, fill=PAPER)
    return img


def render_flow(names, done, sc):
    """流程列：偵測 → 事件成立 → CBBA 分配 → 執行中 → 完成；做過的打勾、目前這一步亮橘色"""
    fb = font(int(13 * sc))
    tmp = ImageDraw.Draw(Image.new("RGBA", (1, 1)))
    rad, gap, pad = int(9 * sc), int(26 * sc), int(14 * sc)
    widths = [2 * rad + int(6 * sc) + text_w(tmp, n, fb) for n in names]
    w = sum(widths) + gap * (len(names) - 1) + 2 * pad
    h = int(38 * sc)
    img = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([0, 0, w - 1, h - 1], radius=h // 2, fill=(17, 20, 26, 215))
    cur = next((i for i, x in enumerate(done) if not x), None)
    x, cy = pad, h // 2
    for i, n in enumerate(names):
        if i:
            col = (95, 211, 141, 255) if done[i] else (255, 255, 255, 70)
            d.line([x - gap + int(4 * sc), cy, x - int(4 * sc), cy], fill=col, width=max(2, int(2 * sc)))
        box = [x, cy - rad, x + 2 * rad, cy + rad]
        if done[i]:
            d.ellipse(box, fill="#0e9f6e")
            k = sc
            d.line([(x + rad - 4 * k, cy), (x + rad - 1 * k, cy + 3 * k), (x + rad + 4.5 * k, cy - 4 * k)], fill=PAPER,
                   width=max(2, int(2 * sc)), joint="curve")
            tc = PAPER
        elif i == cur:
            d.ellipse(box, outline="#f08c00", width=max(2, int(3 * sc)))
            d.ellipse([x + rad - 3 * sc, cy - 3 * sc, x + rad + 3 * sc, cy + 3 * sc], fill="#f08c00")
            tc = "#ffd479"
        else:
            d.ellipse(box, outline=(255, 255, 255, 90), width=max(1, int(2 * sc)))
            tc = "#8a8f98"
        l, t_, _, b = d.textbbox((0, 0), n, font=fb)
        d.text((x + 2 * rad + int(6 * sc) - l, cy - (b - t_) / 2 - t_), n, font=fb, fill=tc)
        x += widths[i] + gap
    return img


def draw_arrow(d, a, b, color, size):
    """在 b 畫指向 a→b 方向的三角形箭頭"""
    ang = math.atan2(b[1] - a[1], b[0] - a[0])
    p1 = (b[0] - size * math.cos(ang - 0.45), b[1] - size * math.sin(ang - 0.45))
    p2 = (b[0] - size * math.cos(ang + 0.45), b[1] - size * math.sin(ang + 0.45))
    d.polygon([b, p1, p2], fill=color)


def dashed(d, a, b, color, width, dash, gap):
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    if L < 1:
        return
    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    s = 0.0
    while s < L:
        e = min(L, s + dash)
        d.line([a[0] + ux * s, a[1] + uy * s, a[0] + ux * e, a[1] + uy * e], fill=color, width=width)
        s = e + gap


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out_dir")
    ap.add_argument("--video", default="gazebo.mp4")
    ap.add_argument("--output", default="gazebo_labeled.mp4")
    ap.add_argument("--t0", type=float, default=None, help="錄影開始的牆上時間（沒有 record.t0 時）")
    ap.add_argument("--t1", type=float, default=None, help="錄影結束的牆上時間（沒有 clock 事件、record.t1 時）")
    ap.add_argument("--camera", default=None, help="鏡頭「x y 高度 水平視角」（正上方往下看；沒給照場景的俯瞰鏡頭）")
    ap.add_argument("--crop", default=None, help="放大視角「x y 寬度(m)」：裁出這一塊放大（2026-12-08）")
    ap.add_argument("--frames", default=None, help="只輸出這幾個時間點（影片秒數，逗號分隔）的 PNG，檢查版面用")
    args = ap.parse_args()

    src = os.path.join(args.out_dir, args.video)
    plan, events = load(args.out_dir)
    # 鏡頭：--camera ＞ 錄影當下記的（demo_plan.json 的 overview_camera，2026-12-15 起）＞ 現在的世界檔。
    # 12/15 以前的 8F 錄影是 60 m 的鏡頭：--camera "4.39 11.27 60 1.0567"
    if args.camera:
        cam = tuple(float(v) for v in args.camera.split())
    elif plan.get("overview_camera"):
        cam = tuple(float(v) for v in plan["overview_camera"])
    else:
        cam = camera(plan.get("world", ""))
    if cam is None:
        sys.exit(f"場景 {plan.get('world')} 的俯瞰鏡頭不是正上方往下看，不支援")
    W, H, fps, duration = probe(src)
    cx, cy, ch, fov = cam
    focal = (W / 2) / math.tan(fov / 2)

    def src_px(x, y, z=0.0):
        s = focal / (ch - z)
        return W / 2 + s * (x - cx), H / 2 - s * (y - cy)

    # 放大視角（--crop，2026-12-08；使用者：不加鏡頭，跑完單純把那一塊放大）：從原影片裁出 (x, y) 為中心、寬 width m 的一塊
    # （長寬比同原影片），放大成原影片的尺寸；標籤照放大後的比例畫（字的大小不變）
    vf, ox, oy, zk = [], 0.0, 0.0, 1.0     # zk：放大倍率（不能叫 k：下面的迴圈用 k 數格，2026-12-09 撞名讓標籤都畫到畫面外）
    zoom = bool(args.crop)
    if zoom:
        zx, zy, zw = (float(v) for v in args.crop.split())
        cw = max(16, min(W, int(round(zw * focal / ch))) // 2 * 2)
        chh = max(16, min(H, int(round(cw * H / W))) // 2 * 2)
        u, v = src_px(zx, zy)
        ox = min(max(0, int(round(u - cw / 2))), W - cw)
        oy = min(max(0, int(round(v - chh / 2))), H - chh)
        zk = W / cw
        vf = ["-vf", f"crop={cw}:{chh}:{ox}:{oy},scale={W}:{H}:flags=lanczos"]
    ppm = focal / ch * zk     # 地面上 1 m 幾個像素（畫視野）

    def px(x, y, z=0.0):
        u, v = src_px(x, y, z)
        return (u - ox) * zk, (v - oy) * zk

    uavs, dogs, dog_name, clock, tasks, doing, subs = build(plan, events, args.out_dir)
    wall, _, how = wall_clock(plan, clock, duration, args.t0, args.t1)
    sc = H / 720.0                    # 版面照畫面高度縮放（720 px 為 1 倍）
    f_tag, f_small, f_hud, f_sub = font(int(13 * sc)), font(int(11 * sc)), font(int(18 * sc)), font(int(15 * sc))
    f_uav = font(int(9 * sc))   # 無人機的名字（2026-12-10 使用者：起降板上三台只隔 1.5 m，標籤疊在一起 → 縮小）
    tracks = {f"uav{v}": tr for v, tr in uavs.items()}
    tracks.update({dog_name[d]: tr for d, tr in dogs.items()})
    ns_dog = {u["ns"]: dog_name.get(u["id"], f"dog{u['id']}") for u in plan.get("dog") or [] if "ns" in u and "id" in u}
    # 場地的牆（8F：site-config/8f/map.yaml；yard 沒有）：視野、往目標的虛線被牆擋（2026-12-15）
    walls = None
    map_yaml = os.path.join(REPO, "site-config", plan.get("world", ""), "map.yaml")
    if os.path.exists(map_yaml):
        try:
            walls = WallMap(map_yaml)
        except (OSError, ValueError, KeyError, IndexError):
            walls = None
    cam_poly = {}       # 固定監視器被牆擋掉之後的視野（不會動，算一次）

    # 事件、派遣、短字幕（2026-12-15）
    ivs = load_assignments(events, dog_name, tracks)
    by_tid = {}
    for iv in ivs:
        by_tid.setdefault(iv["tid"], []).append(iv)
    prio = event_priorities()
    incs = [Incident(eid, s, prio.get(s[-1]["type"], 3), by_tid) for eid, s in load_incidents(args.out_dir).items()]
    incs = [i for i in incs if i.t_conf is not None]          # 一直沒成立的候選不顯示
    hud_subs = build_hud_subs(plan, incs, ivs, ns_dog)
    print(f"事件 {len(incs)} 件、派遣 {len(ivs)} 次、短字幕 {len(hud_subs)} 則")
    cam_hits = {}
    for q in plan.get("sightings") or []:
        cam_hits.setdefault(q["who"], []).append(q["t"])
    for v in cam_hits.values():
        v.sort()

    # 狗的偵測範圍（2026-11-09 使用者：影片看不出狗「看得到」火）：發現火的前後標「dogN 看到 Fk」
    det = plan.get("dog_detect") or {}
    if not det:
        try:
            det = json.load(open(os.path.join(HERE, "config.json"), encoding="utf-8"))["demo"].get("dog_detect") or {}
        except (OSError, KeyError, ValueError):
            det = {}
    det_dwell = float(det.get("dwell", 1.0))
    try:   # 狗的前方相機（fake_nav_body.py --persons）：只在偵測時畫成扇形（2026-12-09）
        pipe = json.load(open(os.path.join(HERE, "config.json"), encoding="utf-8")).get("pipeline") or {}
    except (OSError, ValueError):
        pipe = {}
    dog_cam_range, dog_cam_fov = float(pipe.get("dog_person_range", 10.0)), float(pipe.get("dog_person_fov_deg", 86.0))
    fire_tasks = [x for x in tasks if x["kind"] == "F"]
    dog_seen = {}                    # dogN → [(回報時刻, 火的編號)]
    for e in events:
        if e.get("kind") == "new_task" and e.get("source") == "dog_detect" and e.get("dog") in dog_name:
            pxy = e["msg"]["position"]
            f = next((x["label"] for x in fire_tasks if math.hypot(x["x"] - pxy["x"], x["y"] - pxy["y"]) <= 1.0), "火")
            dog_seen.setdefault(dog_name[e["dog"]], []).append((e["t"], f))

    card_cache = {}

    def draw_frame(im, t, sec):
        d = ImageDraw.Draw(im, "RGBA")

        # --- 地圖：任務標記（出現之後才畫）
        for task in tasks:
            if t < task["t"] or (task["done"] is not None and t >= task["done"]) or \
                    (task.get("done_ivs") is not None and dog_patrol.is_done(task["done_ivs"], t)):
                continue                    # 還沒出現、已經做完（Gazebo 的標記也刪掉了）都不畫
            color = TASK_COLORS[task["kind"]]
            u, v = px(task["x"], task["y"], task["z"])
            r = (16 if task["kind"] == "F" else 9 if task["kind"] in "PG" else 13) * sc
            d.ellipse([u - r, v - r, u + r, v + r], outline=color, width=max(2, int(3 * sc)))
            if task["kind"] == "F":
                draw_tag(d, (u, v - r - 2), task["label"], color, f_tag)
            else:
                draw_tag(d, (u, v + r + 2), task["label"], color, f_tag, anchor="mt")

        # 入侵者、路人現在的位置（照 itest 記的位置，每 1 s 一筆，內插）
        people = []
        for q in plan.get("intruders") or []:
            log = q.get("log") or []
            if not log or not (log[0][0] <= t <= log[-1][0] + 1.0):
                continue
            j_ = max(i_ for i_, row in enumerate(log) if row[0] <= t)
            if j_ + 1 < len(log):
                (ta, xa, ya), (tb, xb, yb) = log[j_], log[j_ + 1]
                k_ = (t - ta) / (tb - ta) if tb > ta else 0.0
                people.append((q, xa + (xb - xa) * k_, ya + (yb - ya) * k_))
            else:
                people.append((q, log[j_][1], log[j_][2]))

        def aim(x, y, within=5.0):
            """要看的點附近（within m）有人 → 那個人現在的位置（人在走，視線跟著人）；否則原本的點"""
            best = min(((math.hypot(px_ - x, py_ - y), px_, py_) for _, px_, py_ in people), default=None)
            return (best[1], best[2]) if best and best[0] <= within else (x, y)

        # --- 偵測中的視野（2026-12-15）：只畫最近有偵測的監視器（停了淡出），其他只留圖示和名字
        for c in plan.get("fixed_cameras") or []:
            u, v = px(c["x"], c["y"])
            hits = cam_hits.get(c["id"], [])
            i = bisect.bisect_right(hits, t)
            a = 0.0
            if i:
                gap = t - hits[i - 1]
                a = 1.0 if gap <= VIEW_HOLD else max(0.0, 1.0 - (gap - VIEW_HOLD) / VIEW_FADE)
            if a > 0:
                rr = float(c.get("radius", 15.0)) * ppm
                yaw, fv = float(c.get("yaw_deg", 0.0)), float(c.get("fov_deg", 360.0))
                box = [u - rr, v - rr, u + rr, v + rr]
                if walls is not None:     # 牆會擋（同 fixed_camera.py 的偵測）
                    if c["id"] not in cam_poly:
                        cam_poly[c["id"]] = view_polygon(walls, c["x"], c["y"], yaw, fv, float(c.get("radius", 15.0)))
                    d.polygon([px(*q) for q in cam_poly[c["id"]]], fill=rgba(VIEW, 0.22 * a), outline=rgba(VIEW, 0.8 * a),
                              width=max(2, int(2 * sc)))
                elif fv >= 359.0:
                    d.ellipse(box, fill=rgba(VIEW, 0.22 * a), outline=rgba(VIEW, 0.8 * a), width=max(2, int(2 * sc)))
                else:   # 影像的角度從 +x 順時針；ENU 的 yaw 逆時針 → 取負
                    d.pieslice(box, -yaw - fv / 2, -yaw + fv / 2, fill=rgba(VIEW, 0.22 * a), outline=rgba(VIEW, 0.8 * a),
                               width=max(2, int(2 * sc)))
            rc = 5 * sc
            d.rounded_rectangle([u - rc, v - rc, u + rc, v + rc], radius=2, fill=VIEW if a > 0 else "#5d6b78",
                                outline=PAPER, width=1)
            draw_tag(d, (u, v - rc - 1), c["id"], rgba(VIEW, 0.9) if a > 0 else "#3d4650c8", f_small)
        seeing = {}     # 正在偵測的 agent → 看到的點（最近 1 s 內的偵測）
        for q in plan.get("sightings") or []:
            if t - 1.0 <= q["t"] <= t and q["who"] in tracks:
                seeing[q["who"]] = (q["x"], q["y"])
        for who, (sx, sy) in seeing.items():
            if not who.startswith("dog"):
                continue
            p = tracks[who].at(t)
            if p is None:
                continue
            u, v = px(*p[:2])
            ax, ay = aim(sx, sy)
            yaw = math.degrees(math.atan2(ay - p[1], ax - p[0]))
            rr = dog_cam_range * ppm
            if walls is not None:
                poly = view_polygon(walls, p[0], p[1], yaw, dog_cam_fov, dog_cam_range, step_deg=2.0)
                d.polygon([px(*q) for q in poly], fill=rgba(VIEW, 0.22), outline=rgba(VIEW, 0.8), width=max(2, int(2 * sc)))
            else:
                d.pieslice([u - rr, v - rr, u + rr, v + rr], -yaw - dog_cam_fov / 2, -yaw + dog_cam_fov / 2,
                           fill=rgba(VIEW, 0.22), outline=rgba(VIEW, 0.8), width=max(2, int(2 * sc)))

        # --- 任務路徑（2026-12-15）：接任務 → 現在的實際軌跡（UAV 藍、狗橘），還沒到時虛線＋箭頭指向目標紅點；任務結束後淡出
        for iv in ivs:
            tend = iv["t1"] if iv["t1"] is not None else float("inf")
            if t < iv["t0"] or t > tend + PATH_FADE:
                continue
            a = 1.0 if t <= tend else 1.0 - (t - tend) / PATH_FADE
            tr = tracks.get(iv["who"])
            if tr is None:
                continue
            col = UAV_PATH if iv["who"].startswith("uav") else DOG_PATH
            pts = [px(*q) for q in tr.segment(iv["t0"], min(t, tend))]
            lw = max(2, int(2 * sc))     # 2026-12-15：3 → 2 px（8F 的路徑看起來貼到牆上，主要是透視，見 8f_layout.yaml 的 overview）
            if len(pts) >= 2:
                d.line(pts, fill=rgba(col, 0.9 * a), width=lw, joint="curve")
            gx, gy = target_at(iv, min(t, tend))
            tx, ty = px(gx, gy)
            if pts and (iv["arrive"] is None or iv["arrive"] > t):
                here = tr.at(min(t, tend))
                # 往目標的虛線只在看得到目標時畫（2026-12-15：8F 的直線穿過牆，看起來像會穿牆飛）；被牆擋住時箭頭改指移動方向
                los = walls is None or here is None or not walls.blocked(here[0], here[1], gx, gy, skip0=0.0, skip1=0.0)
                if los:
                    dashed(d, pts[-1], (tx, ty), rgba(col, 0.75 * a), max(1, int(2 * sc)), 6 * sc, 5 * sc)
                    aim_xy = (tx, ty)
                else:
                    back = next((q for q in reversed(pts[:-1]) if math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1]) > 6 * sc),
                                None)
                    aim_xy = (2 * pts[-1][0] - back[0], 2 * pts[-1][1] - back[1]) if back else None
                L = math.hypot(aim_xy[0] - pts[-1][0], aim_xy[1] - pts[-1][1]) if aim_xy else 0.0
                if L > 1.0 and (not los or L > 14 * sc):     # 箭頭放在 agent 前方一點
                    f_ = 12 * sc / L
                    head = (pts[-1][0] + (aim_xy[0] - pts[-1][0]) * f_ * 1.8, pts[-1][1] + (aim_xy[1] - pts[-1][1]) * f_ * 1.8)
                    draw_arrow(d, pts[-1], head, rgba(col, a), 9 * sc)
            rt = 5 * sc
            d.ellipse([tx - rt, ty - rt, tx + rt, ty + rt], fill=rgba(TARGET, a), outline=rgba("#ffffff", a), width=2)

        # --- agent
        for who, tr in tracks.items():
            p = tr.at(t)
            if p is None:
                continue
            u, v = px(*p)
            uav = who.startswith("uav")
            r = (6 if uav else 9) * sc
            d.ellipse([u - r, v - r, u + r, v + r], outline=PAPER, width=3 if uav else 4)
            d.ellipse([u - r, v - r, u + r, v + r], outline=UAV_PATH if uav else DOG_PATH, width=2)
            absent = uav and who[3:].isdigit() and int(who[3:]) in (plan.get("uav_absent") or [])
            draw_tag(d, (u, v - r - 1), agent_label(who) + ("（缺席）" if absent else ""), PAPER, f_uav if uav else f_small,
                     fg=INK, border=UAV_PATH if uav else DOG_PATH)
        for who, hits in dog_seen.items():       # 狗的模擬偵測看到火（舊的 dog_detect）：只標字
            hit = next((f for tr_, f in hits if tr_ - det_dwell - 1.0 <= t <= tr_ + 4.0), None)
            p = tracks[who].at(t) if who in tracks else None
            if hit and p is not None:
                u, v = px(*p[:2])
                draw_tag(d, (u, v - 26 * sc), f"{agent_label(who)} 看到 {hit}", TASK_COLORS["F"], f_tag)

        # 視線（2026-12-09）：CBBA 任務的 inspect 期間（標「拍照中」），或正在偵測時，從 agent 畫到看的人現在的位置
        lines = {}
        for q in plan.get("inspections") or []:
            if q["t0"] <= t <= q["t1"] and q["who"] in tracks:
                lines[q["who"]] = (aim(q["x"], q["y"]), True)
        for who, (sx, sy) in seeing.items():
            if who not in lines:
                lines[who] = (aim(sx, sy), False)
        for who, ((tx, ty), shooting) in lines.items():
            p = tracks[who].at(t)
            if p is None:
                continue
            (u0, v0), (u1, v1) = px(*p), px(tx, ty)
            d.line([u0, v0, u1, v1], fill=rgba(VIEW, 0.95), width=max(2, int(2 * sc)))
            if shooting:
                draw_tag(d, (u0, v0 + 14 * sc), "拍照中", VIEW, f_small, fg=PAPER, anchor="mt")

        # 入侵者：紅色圓環強調（2026-12-09）；路人：灰藍色細圓環
        for q, x_, y_ in people:
            u, v = px(x_, y_, 1.7)
            if q.get("bystander"):
                r = 9 * sc
                d.ellipse([u - r, v - r, u + r, v + r], outline=TASK_COLORS["W"], width=2)
                draw_tag(d, (u, v - r - 2), f"路人 {q['name']}", TASK_COLORS["W"], f_small, fg=PAPER)
            else:
                r = 15 * sc
                d.ellipse([u - r, v - r, u + r, v + r], outline=PAPER, width=6)
                d.ellipse([u - r, v - r, u + r, v + r], outline="#e01b1b", width=4)
                draw_tag(d, (u, v - r - 2), f"入侵者 {q['name']}", "#e01b1b", f_small, fg=PAPER)

        # --- 主事件卡＋事件佇列（右上；2026-12-15）
        vis = [(i, i.alpha(t)) for i in incs]
        vis = [x for x in vis if x[1] > 0]
        open_ = sorted((x for x in vis if x[0].is_open(t)), key=lambda x: (x[0].prio, x[0].t_conf))
        done_ = sorted((x for x in vis if not x[0].is_open(t)), key=lambda x: -x[0].t_end)
        order = open_ + done_
        margin = int(12 * sc)
        main = None
        if order:
            main, ma = order[0]
            csc = sc * (0.8 if zoom else 1.0)
            s = main.at(t)
            srcs = []
            for x in s["sources"]:
                z_ = source_zh(x, ns_dog)
                if z_ not in srcs:
                    srcs.append(z_)
            src_line = "、".join(srcs[:3]) + (" 等" if len(srcs) > 3 else "") + " 偵測｜信心值 " + \
                (f"{s['conf']:.2f}" if s["conf"] > 0 else "累積中")
            rows = main.role_rows(t)
            accent = "#e01b1b" if main.prio == 0 else "#f2bf0d" if main.prio == 1 else "#6fa8dc"
            key = (main.eid, s["state"], src_line, tuple(rows), csc)
            card = card_cache.get(key)
            if card is None:
                card = card_cache[key] = render_card(f"{EVENT_ZH.get(main.type, main.type)} {main.eid}",
                                                     STATE_ZH.get(s["state"], s["state"]),
                                                     STATE_COLOR.get(s["state"], "#2563eb"), src_line, rows, accent, csc)
            blit(im, card, (W - margin - card.width, margin), ma)
            y = margin + card.height + int(6 * sc)
            if not zoom:      # 放大版不放佇列（避免又遮住目標）
                rest = order[1:]
                for inc, a in rest[:2]:
                    s2 = inc.at(t)
                    who = sorted({r[0] for r in inc.role_rows(t) if r[0] != "—"})
                    txt = f"{EVENT_ZH.get(inc.type, inc.type)} {inc.eid}｜{'、'.join(who[:2]) or '待分配'}｜" \
                        f"{STATE_ZH.get(s2['state'], s2['state'])}"
                    acc = "#e01b1b" if inc.prio == 0 else "#f2bf0d" if inc.prio == 1 else "#6fa8dc"
                    key = ("line", txt, acc, sc)
                    ln = card_cache.get(key) or card_cache.setdefault(key, render_line(txt, acc, sc))
                    blit(im, ln, (W - margin - ln.width, y), a)
                    y += ln.height + int(4 * sc)
                if len(rest) > 2:
                    txt = f"＋{len(rest) - 2} 個事件"
                    key = ("more", txt, sc)
                    ln = card_cache.get(key) or card_cache.setdefault(key, render_line(txt, None, sc, w=int(120 * sc)))
                    blit(im, ln, (W - margin - ln.width, y), 1.0)

            # --- 流程列（下方置中，只對應主事件；離底部留給播放器的進度列）
            names, done = main.steps(t)
            key = ("flow", tuple(names), tuple(done), sc)
            fl = card_cache.get(key) or card_cache.setdefault(key, render_flow(names, done, sc))
            blit(im, fl, ((W - fl.width) / 2, H - fl.height - int(46 * sc)), ma)

        # --- 左上：計時器；短字幕（剛剛發生什麼，最多 3 行、4.5 s 後淡出；放大版不放）
        draw_tag(d, (60 * sc, 8 * sc), f"{int(sec // 60):02d}:{int(sec % 60):02d}", INK + "c0", f_hud, anchor="mt")
        if not zoom:
            recent = [x for x in hud_subs if x[0] <= t < x[0] + SUB_SHOW][-SUB_MAX:]
            for j, (t0, text) in enumerate(reversed(recent)):
                a = min(1.0, (t0 + SUB_SHOW - t) / SUB_FADE)
                yy = 44 * sc + 30 * sc * j
                l_, t_, r_, b_ = d.textbbox((0, 0), text, font=f_sub)
                d.rounded_rectangle([12 * sc, yy - 4 * sc, 12 * sc + r_ - l_ + 20 * sc, yy + b_ - t_ + 6 * sc],
                                    radius=int(5 * sc), fill=(17, 20, 26, int(200 * a)))
                d.text((22 * sc - l_, yy + 1 - t_), text, font=f_sub, fill=(255, 255, 255, int(255 * a)))

            # 左下小圖例（3 項）
            items = [("偵測中的攝影機視野", VIEW, "fan"), ("UAV 任務路徑", UAV_PATH, "line"), ("狗機器人任務路徑", DOG_PATH, "line")]
            lh = int(20 * sc)
            bw = int(150 * sc)
            x0, y0 = int(12 * sc), H - int(12 * sc) - lh * len(items) - int(8 * sc)
            d.rounded_rectangle([x0, y0, x0 + bw, H - int(12 * sc)], radius=int(5 * sc), fill=(255, 255, 255, 210))
            for j, (text, c, kind) in enumerate(items):
                yy = y0 + int(4 * sc) + lh * j
                cy_ = yy + lh // 2
                if kind == "fan":
                    rr = 9 * sc
                    d.pieslice([x0 + 8 * sc - rr, cy_ - rr + 4 * sc, x0 + 8 * sc + rr, cy_ + rr + 4 * sc], -70, -20,
                               fill=rgba(c, 0.5), outline=c)
                else:
                    d.line([x0 + 6 * sc, cy_, x0 + 22 * sc, cy_], fill=c, width=max(2, int(3 * sc)))
                d.text((x0 + 28 * sc, yy + 2 * sc), text, font=f_small, fill=INK)

    # 只輸出幾格 PNG（檢查版面用，不用重做整支影片）
    if args.frames:
        for sec in (float(v) for v in args.frames.split(",")):
            raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", f"{sec:.3f}", "-i", src, "-frames:v", "1", *vf,
                                  "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True, check=True).stdout
            im = Image.frombytes("RGB", (W, H), raw[:W * H * 3])
            draw_frame(im, wall(sec), sec)
            path = os.path.join(args.out_dir, f"{os.path.splitext(args.output)[0]}_{int(sec):04d}.png")
            im.save(path)
            print(path)
        return

    dec = subprocess.Popen(["ffmpeg", "-v", "error", "-i", src, *vf, "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                           stdout=subprocess.PIPE)
    out = os.path.join(args.out_dir, args.output)
    enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                            "-r", f"{fps:g}", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", out],
                           stdin=subprocess.PIPE)
    frame_bytes = W * H * 3
    k = 0
    while True:
        raw = dec.stdout.read(frame_bytes)
        if len(raw) < frame_bytes:
            break
        im = Image.frombytes("RGB", (W, H), raw)
        draw_frame(im, wall(k / fps), k / fps)
        enc.stdin.write(im.tobytes())
        k += 1
    enc.stdin.close()
    enc.wait()
    dec.wait()
    print(f"{out}（{k} 格，時間對齊：{how}）")


if __name__ == "__main__":
    main()
