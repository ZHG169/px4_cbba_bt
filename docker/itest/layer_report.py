#!/usr/bin/env python3
"""layer_ab.sh 的報告（2026-12-11）：每個時段一節，寫到 <輸出目錄>/report.md。

    python3 layer_report.py docker/itest/out/layers_<時間>

每個時段：
  總表一行：各容器 RcvbufErrors 增量（丟掉的比例）、三路影像（探針的 Hz、MB/s、延遲 p95、最長間隔）、
           Nav2（接單延遲 p50／p95／最大、沒接單、失敗沒錯誤碼、bt_navigator 等不到 controller_server 接單）、CBBA 降級的 log
  細節：udp_sampler 的網卡流量、丟包最多的程式
時間對齊：ROS 的 log 每行有 [epoch 秒]；探針、壓測的 CSV 是牆上時間。
"""
import csv
import glob
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import udp_sampler  # noqa: E402

EPOCH = re.compile(r"\[(\d{10}\.\d+)\]")
CBBA_PATTERNS = [
    ("鄰居不參與", "不參與出價"),
    ("持有者失聯", "失聯：先鎖著"),
    ("同機號衝突", "同機號衝突"),
    ("時鐘偏差", "時鐘：機號"),
    ("孤兒任務", "沒有人得標"),
]


def pct(v, q):
    if not v:
        return math.nan
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))]


def f(v, fmt="{:.2f}"):
    return "—" if v is None or (isinstance(v, float) and math.isnan(v)) else fmt.format(v)


def log_events(paths, needle, t0, t1):
    n = 0
    for p in paths:
        for line in open(p, encoding="utf-8", errors="replace"):
            if needle in line:
                m = EPOCH.search(line)
                if m and t0 <= float(m.group(1)) <= t1:
                    n += 1
    return n


def neighbor_dips(paths, t0, t1):
    """「收斂：N 個任務，M 個鄰居」：M 比這個節點看過的最多還少的次數（有鄰居掉線）"""
    dips = 0
    for p in paths:
        best = 0
        for line in open(p, encoding="utf-8", errors="replace"):
            m = re.search(r"收斂：\d+ 個任務，(\d+) 個鄰居", line)
            e = EPOCH.search(line)
            if not m or not e:
                continue
            k = int(m.group(1))
            if t0 <= float(e.group(1)) <= t1 and k < best:
                dips += 1
            best = max(best, k)
    return dips


def probes(out, t0, t1):
    res = {}
    for k in (1, 2, 3):
        rows = []
        for p in glob.glob(os.path.join(out, f"probe_uav{k}_*.csv")):
            for r in csv.DictReader(open(p)):
                t = float(r["t_wall"])
                if t0 <= t <= t1:
                    rows.append(r)
        if not rows:
            continue
        num = lambda key: [float(r[key]) for r in rows if r[key] not in ("", "nan")]  # noqa: E731
        hz, mb, lat, gap = num("hz"), num("mb_s"), num("lat_p95"), num("gap_max")
        res[k] = (sum(hz) / len(hz) if hz else math.nan, sum(mb) / len(mb) if mb else math.nan,
                  max(lat) if lat else math.nan, max(gap) if gap else math.nan,
                  f"{rows[-1]['width']}x{rows[-1]['height']} {rows[-1]['encoding']}")
    return res


def nav2(out, name, t0, t1):
    acks, counts = [], {}
    for p in glob.glob(os.path.join(out, f"goals_{name}_*.csv")):
        for r in csv.DictReader(open(p)):
            counts[r["result"]] = counts.get(r["result"], 0) + 1
            if r.get("ack_s"):
                acks.append(float(r["ack_s"]))
    timeouts = log_events(glob.glob(os.path.join(out, "nav2_*.log")),
                          "Timed out while waiting for action server to acknowledge goal request", t0, t1)
    return acks, counts, timeouts


def main():
    out = sys.argv[1]
    wins = [(r["name"], float(r["t0"]), float(r["t1"])) for r in csv.DictReader(open(os.path.join(out, "windows.csv")))]
    data = udp_sampler.load(os.path.join(out, "udp"))
    cbba_logs = glob.glob(os.path.join(out, "cbba_*.log")) + glob.glob(os.path.join(out, "gateway.log"))
    head = ["# 分層 A/B：UDP 丟包", "", f"輸出 `{out}`；說明在 `docker/itest/layer_ab.sh` 開頭。", "",
            "## 總表", "",
            "| 時段 | 秒 | sim 丟包 | uav1/2/3 丟包 | dog1/2/3 丟包 | gcs 丟包 | 影像 uav1/2/3（Hz、MB/s、延遲 p95 s、最長間隔 s） | "
            "Nav2 接單 p50/p95/最大 s | 沒接單、失敗沒錯誤碼、等不到接單 | CBBA 降級 |",
            "|---|---|---|---|---|---|---|---|---|---|"]
    detail = ["", "## 各時段細節", ""]
    for name, t0, t1 in wins:
        st = udp_sampler.window_stats(data, t0, t1)
        cont = st["containers"]

        def drop(c):
            if c not in cont:
                return "—"
            i, e = cont[c]
            return f"{e}（{100.0 * e / max(i + e, 1):.2f} %）"
        pr = probes(out, t0, t1)
        img = "<br>".join(f"uav{k}：{f(v[0], '{:.1f}')} Hz、{f(v[1])}、{f(v[2])}、{f(v[3])}" for k, v in sorted(pr.items())) or "—"
        acks, counts, tos = nav2(out, name, t0, t1)
        nav = f"{f(pct(acks, 0.5), '{:.3f}')}/{f(pct(acks, 0.95), '{:.3f}')}/{f(max(acks) if acks else None, '{:.3f}')}"
        navf = f"{counts.get('no_ack', 0)}、{counts.get('fail_code0', 0)}、{tos}（目標 {sum(counts.values())}）"
        cb = [(lab, log_events(cbba_logs, needle, t0, t1)) for lab, needle in CBBA_PATTERNS]
        dips = neighbor_dips(cbba_logs, t0, t1)
        cbt = "、".join(f"{lab} {n}" for lab, n in cb if n) + (f"、鄰居數下降 {dips}" if dips else "")
        cbt = (cbt.lstrip("、") or "0") if cbba_logs else "—（沒有 cbba_node）"
        head.append(f"| {name} | {t1 - t0:.0f} | {drop('cbba_sim')} | "
                    f"{' / '.join(drop(f'cbba_uav{k}') for k in (1, 2, 3))} | "
                    f"{' / '.join(drop(f'cbba_dog{k}') for k in (1, 2, 3))} | {drop('cbba_gcs')} | {img} | {nav} | {navf} | {cbt} |")
        detail.append(udp_sampler.fmt_window(name, st))
        if pr:
            detail.append("影像格式：" + "、".join(f"uav{k} {v[4]}" for k, v in sorted(pr.items())) + "\n")
    text = "\n".join(head + detail) + "\n"
    with open(os.path.join(out, "report.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    print(text)


if __name__ == "__main__":
    main()
