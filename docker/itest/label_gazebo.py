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
要主機的 ffmpeg、Pillow 和中文字型（Noto Sans CJK；沒有時用預設字型，中文會變方塊）。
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
    if not pose:
        return None
    x, y, z, _, pitch, yaw = (float(v) for v in pose.split())
    if abs(pitch - math.pi / 2) > 0.01 or abs(yaw - math.pi / 2) > 0.01:
        return None
    return x, y, z, g.OVERVIEW_FOV.get(world, 1.05)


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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out_dir")
    ap.add_argument("--video", default="gazebo.mp4")
    ap.add_argument("--output", default="gazebo_labeled.mp4")
    ap.add_argument("--t0", type=float, default=None, help="錄影開始的牆上時間（沒有 record.t0 時）")
    ap.add_argument("--t1", type=float, default=None, help="錄影結束的牆上時間（沒有 clock 事件、record.t1 時）")
    ap.add_argument("--camera", default=None, help="鏡頭「x y 高度 水平視角」（正上方往下看；沒給照場景的俯瞰鏡頭）")
    ap.add_argument("--crop", default=None, help="放大視角「x y 寬度(m)」：裁出這一塊放大（2026-12-08）")
    args = ap.parse_args()

    src = os.path.join(args.out_dir, args.video)
    plan, events = load(args.out_dir)
    cam = tuple(float(v) for v in args.camera.split()) if args.camera else camera(plan.get("world", ""))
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
    if args.crop:
        zx, zy, zw = (float(v) for v in args.crop.split())
        cw = max(16, min(W, int(round(zw * focal / ch))) // 2 * 2)
        chh = max(16, min(H, int(round(cw * H / W))) // 2 * 2)
        u, v = src_px(zx, zy)
        ox = min(max(0, int(round(u - cw / 2))), W - cw)
        oy = min(max(0, int(round(v - chh / 2))), H - chh)
        zk = W / cw
        vf = ["-vf", f"crop={cw}:{chh}:{ox}:{oy},scale={W}:{H}:flags=lanczos"]
    ppm = focal / ch * zk     # 地面上 1 m 幾個像素（畫偵測範圍、監視器範圍的圓）

    def px(x, y, z=0.0):
        u, v = src_px(x, y, z)
        return (u - ox) * zk, (v - oy) * zk

    uavs, dogs, dog_name, clock, tasks, doing, subs = build(plan, events, args.out_dir)
    wall, _, how = wall_clock(plan, clock, duration, args.t0, args.t1)
    f_tag, f_small, f_hud, f_sub = font(13), font(11), font(18), font(17)
    f_uav = font(9)   # 無人機的名字（2026-12-10 使用者：起降板上三台只隔 1.5 m，標籤疊在一起 → 縮小）
    tracks = {f"uav{v}": tr for v, tr in uavs.items()}
    tracks.update({dog_name[d]: tr for d, tr in dogs.items()})

    # 狗的偵測範圍（2026-11-09 使用者：影片看不出狗「看得到」火）：demo.dog_detect.radius（10 m）的圓跟著狗；
    # 平常淡色虛線，發現火的前後（持續 dwell 秒開始、回報後 4 s）那隻狗的圓變紅、實線，標「dogN 看到 Fk」
    det = plan.get("dog_detect") or {}
    if not det:
        try:
            det = json.load(open(os.path.join(HERE, "config.json"), encoding="utf-8"))["demo"].get("dog_detect") or {}
        except (OSError, KeyError, ValueError):
            det = {}
    det_r, det_dwell = float(det.get("radius", 0.0)), float(det.get("dwell", 1.0))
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
        t = wall(k / fps)
        im = Image.frombytes("RGB", (W, H), raw)
        d = ImageDraw.Draw(im, "RGBA")

        # 任務（出現之後才畫）
        for task in tasks:
            if t < task["t"] or (task["done"] is not None and t >= task["done"]) or \
                    (task.get("done_ivs") is not None and dog_patrol.is_done(task["done_ivs"], t)):
                continue                    # 還沒出現、已經做完（Gazebo 的標記也刪掉了）都不畫
            color = TASK_COLORS[task["kind"]]
            u, v = px(task["x"], task["y"], task["z"])
            r = 16 if task["kind"] == "F" else 9 if task["kind"] in "PG" else 13      # 巡邏點的圓盤小一號（直徑 2 m）
            d.ellipse([u - r, v - r, u + r, v + r], outline=color, width=3)
            # 火的名字放在圓圈上方、任務放下方：任務點同時起火（T2 + F2）時不會疊在一起
            if task["kind"] == "F":
                draw_tag(d, (u, v - r - 2), task["label"], color, f_tag)
            else:
                draw_tag(d, (u, v + r + 2), task["label"], color, f_tag, anchor="mt")

        # 入侵者、路人現在的位置（照 itest 記的位置，每 1 s 一筆，內插）：視線、紅色圓環都用它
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

        # 2026-12-09（使用者）：拿掉常駐的大虛線圓；固定監視器用淡藍色扇形視野（一直開著）；狗只在偵測時畫半透明橘色視野；
        # 沒在偵測的感測器不畫範圍
        for c in plan.get("fixed_cameras") or []:
            u, v = px(c["x"], c["y"])
            rr = float(c.get("radius", 15.0)) * ppm
            yaw, fov = float(c.get("yaw_deg", 0.0)), float(c.get("fov_deg", 360.0))
            box = [u - rr, v - rr, u + rr, v + rr]
            if fov >= 359.0:
                d.ellipse(box, fill="#7ec8ff38", outline="#5aa9e6a0", width=2)
            else:   # 影像的角度從 +x 順時針；ENU 的 yaw 逆時針 → 取負
                d.pieslice(box, -yaw - fov / 2, -yaw + fov / 2, fill="#7ec8ff38", outline="#5aa9e6a0", width=2)
            draw_tag(d, (u, v), f"監視器 {c['id']}", "#3c7fb8d8", f_small)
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
            d.pieslice([u - rr, v - rr, u + rr, v + rr], -yaw - dog_cam_fov / 2, -yaw + dog_cam_fov / 2,
                       fill="#ff8c0040", outline="#ff8c00a0", width=2)
        for who, hits in dog_seen.items():       # 狗的模擬偵測看到火（舊的 dog_detect）：只標字
            hit = next((f for tr_, f in hits if tr_ - det_dwell - 1.0 <= t <= tr_ + 4.0), None)
            p = tracks[who].at(t) if who in tracks else None
            if hit and p is not None:
                u, v = px(*p[:2])
                draw_tag(d, (u, v - 26), f"{who} 看到 {hit}", TASK_COLORS["F"], f_tag)

        # 載具
        for who, tr in tracks.items():
            p = tr.at(t)
            if p is None:
                continue
            u, v = px(*p)
            uav = who.startswith("uav")
            r = 6 if uav else 9      # 無人機 11 → 6（2026-12-10，同上）
            d.ellipse([u - r, v - r, u + r, v + r], outline=PAPER, width=3 if uav else 4)
            d.ellipse([u - r, v - r, u + r, v + r], outline=INK, width=1 if uav else 2)
            # 缺席的無人機（uav_absent，2026-12-08）：停在起降板，標「缺席」
            absent = uav and who[3:].isdigit() and int(who[3:]) in (plan.get("uav_absent") or [])
            draw_tag(d, (u, v - r - 1), who + ("（缺席）" if absent else ""), PAPER, f_uav if uav else f_small, fg=INK, border=INK)

        # 橘色視線（2026-12-09）：CBBA 任務的 inspect 期間（標「拍照中」），或正在偵測時（無人機的下視相機、狗的前方相機），
        # 從 agent 畫到看的人現在的位置（人在走，視線跟著人；附近沒有人就是要看的點）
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
            d.line([u0, v0, u1, v1], fill="#ff8c00", width=3)
            if shooting:
                draw_tag(d, (u0, v0 + 14), "拍照中", "#ff8c00", f_small, fg=PAPER, anchor="mt")

        # 入侵者：紅色圓環強調（2026-12-09）；路人：灰藍色細圓環
        for q, x_, y_ in people:
            u, v = px(x_, y_, 1.7)
            if q.get("bystander"):
                d.ellipse([u - 9, v - 9, u + 9, v + 9], outline=TASK_COLORS["W"], width=2)
                draw_tag(d, (u, v - 11), f"路人 {q['name']}", TASK_COLORS["W"], f_small, fg=PAPER)
            else:
                d.ellipse([u - 15, v - 15, u + 15, v + 15], outline=PAPER, width=6)
                d.ellipse([u - 15, v - 15, u + 15, v + 15], outline="#e01b1b", width=4)
                draw_tag(d, (u, v - 17), f"入侵者 {q['name']}", "#e01b1b", f_small, fg=PAPER)

        # 左上：影片時間（影片照模擬時間錄，播放的快慢和這個時間一致）；右上：圖例
        sec = k / fps
        draw_tag(d, (60, 8), f"{int(sec // 60):02d}:{int(sec % 60):02d}", INK + "c0", f_hud, anchor="mt")
        # 圖例（2026-11-30 照新的任務形式）：無人機巡邏點、狗巡邏點、巡檢需求、人工指派、火警、入侵者、禁狗區
        legend = [("無人機巡邏點", TASK_COLORS["G"]), ("狗巡邏點", TASK_COLORS["P"]), ("巡檢需求", TASK_COLORS["T"]),
                  ("人工指派", TASK_COLORS["M"]), ("火警", TASK_COLORS["F"]), ("入侵者", TASK_COLORS["I"]),
                  ("禁狗區", ZONE_COLOR), ("禁飛區", NOFLY_COLOR), ("監視器視野", "#5aa9e6"), ("偵測中視野", "#ff8c00")]
        lx, ly = W - 140, 8
        d.rounded_rectangle([lx - 8, ly - 4, W - 6, ly + 22 * len(legend) + 2], radius=4, fill=PAPER + "d8")
        for j, (text, c) in enumerate(legend):
            yy = ly + 22 * j
            d.ellipse([lx, yy + 3, lx + 14, yy + 17], outline=c, width=3)
            d.text((lx + 22, yy), text, font=f_small, fill=INK)

        # 左上（時間下方）：最近 8 s 的事件（最多 3 則，最新的在最上面）。2026-11-05 使用者：放在下方會被播放器的
        # 進度列擋住
        recent = [s for s in subs if t - (10.0 if s[2] == "S" else 8.0) <= s[0] <= t][-4:]
        for j, (_, text, kind) in enumerate(reversed(recent)):
            yy = 44 + 28 * j
            l_, t_, r_, b_ = d.textbbox((0, 0), text, font=f_sub)
            d.rounded_rectangle([12, yy - 3, 12 + r_ - l_ + 26, yy + b_ - t_ + 7], radius=4, fill=INK + "c8")
            d.rectangle([12, yy - 3, 18, yy + b_ - t_ + 7], fill=TASK_COLORS.get(kind, PAPER))
            d.text((24 - l_, yy + 2 - t_), text, font=f_sub, fill=PAPER)

        enc.stdin.write(im.tobytes())
        k += 1
    enc.stdin.close()
    enc.wait()
    dec.wait()
    print(f"{out}（{k} 格，時間對齊：{how}）")


if __name__ == "__main__":
    main()
