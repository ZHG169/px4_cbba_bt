#!/usr/bin/env python3
"""各容器 UDP 丟包的取樣與統計（2026-12-11；在主機跑，用 docker exec 讀容器的 /proc，不在容器裡加訂閱者、不改流量）。

為什麼：sim 容器的 RcvbufErrors 累計 23 %（docs/nav2_udp_drop_analysis.md），要找出從哪一層開始丟、丟在哪個程式的 socket。

取樣（每 --interval 秒，每個容器一次 docker exec）：
  snmp.csv     t, container, in_datagrams, rcvbuf_errors            ← /proc/net/snmp 的 Udp（整個容器的網路命名空間）
  iface.csv    t, container, iface, addr, rx_bytes, rx_packets, tx_bytes, tx_packets   ← /proc/net/dev（lo＝容器內 DDS 繞回自己）
  sockets.csv  t, container, pid, label, inode, local, rb, drops    ← ss -uamnpe 的 skmem d（每個 socket 被丟的封包，累計）
               （每 --sock-every 次取樣做一次；label 從 /proc/<pid>/cmdline 取：__ns＋__node、python 腳本名或程式名）

用法：
  udp_sampler.py record OUT_DIR [--containers cbba_sim cbba_uav1 …] [--interval 5] [--sock-every 2]
      一直取樣到收到 SIGTERM／SIGINT（或 --duration 秒）
  udp_sampler.py report OUT_DIR --windows windows.csv [--md report.md]
      windows.csv 每行「名稱,t0,t1」（epoch 秒）；印出每個時段各容器的 ΔRcvbufErrors、各網卡流量、丟最多的 socket

統計的基準：每個序列取「t0 之前（含）最後一筆」當起點、「t1 之前（含）最後一筆」當終點；t0 之前沒出現過的 socket 起點當 0
（時段中途才開的程式）；時段中途關掉的 socket 用它最後一筆。
"""
import argparse
import bisect
import csv
import os
import re
import signal
import subprocess
import sys
import time
from collections import defaultdict

PROBE = ("cat /proc/net/snmp; echo '==DEV'; cat /proc/net/dev; echo '==ADDR'; ip -4 -o addr 2>/dev/null")
SOCKS = ("ss -uamnpe 2>/dev/null; echo '==CMD'; "
         "for p in $(ss -uanp 2>/dev/null | grep -o 'pid=[0-9]*' | cut -d= -f2 | sort -u); do "
         "printf '%s ' \"$p\"; tr '\\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-400; echo; done")


def default_containers():
    r = subprocess.run(["docker", "ps", "--format", "{{.Names}}"], capture_output=True, text=True)
    return sorted(n for n in r.stdout.split() if n.startswith("cbba_"))


def dexec(container, script, timeout=10.0, user="root"):
    try:
        r = subprocess.run(["docker", "exec", "-u", user, container, "bash", "-c", script],
                           capture_output=True, text=True, timeout=timeout)
        return r.stdout
    except subprocess.TimeoutExpired:
        return ""


def parse_probe(text):
    """回傳 (in_datagrams, rcvbuf_errors, [(iface, addr, rx_b, rx_p, tx_b, tx_p)])"""
    udp, dev, addrs = None, [], {}
    part = "snmp"
    hdr = None
    for line in text.splitlines():
        if line == "==DEV":
            part = "dev"
            continue
        if line == "==ADDR":
            part = "addr"
            continue
        if part == "snmp" and line.startswith("Udp:"):
            f = line.split()
            if hdr is None:
                hdr = f[1:]
            else:
                v = dict(zip(hdr, (int(x) for x in f[1:])))
                udp = (v.get("InDatagrams", 0), v.get("RcvbufErrors", 0))
        elif part == "dev" and ":" in line:
            name, rest = line.split(":", 1)
            f = rest.split()
            if len(f) >= 10:
                dev.append((name.strip(), int(f[0]), int(f[1]), int(f[8]), int(f[9])))
        elif part == "addr":
            f = line.split()
            if len(f) >= 4:
                addrs[f[1].split("@")[0]] = f[3]
    if udp is None:
        return None
    return udp[0], udp[1], [(n, addrs.get(n, ""), rb, rp, tb, tp) for n, rb, rp, tb, tp in dev]


def label_of(cmd):
    """程式的名稱：ROS 節點用 __ns＋__node；python 用腳本名；其他用程式名"""
    node = re.search(r"__node:=(\S+)", cmd)
    ns = re.search(r"__ns:=(\S+)", cmd)
    if node:
        return (ns.group(1).rstrip("/") + "/" if ns else "") + node.group(1)
    args = cmd.split()
    if not args:
        return "?"
    if os.path.basename(args[0]).startswith("python") and len(args) > 1:
        script = next((a for a in args[1:] if not a.startswith("-")), args[1])
        return os.path.basename(script)
    base = os.path.basename(args[0])
    # Nav2 的 launch 底下的節點：沒有 __node 時用 ros 參數裡的 --params-file 也看不出，就用執行檔名＋ns
    return base + (f" {ns.group(1)}" if ns else "")


def parse_socks(text):
    """回傳 [(pid, label, inode, local, rb, drops)]"""
    sock_part, _, cmd_part = text.partition("==CMD")
    cmds = {}
    for line in cmd_part.splitlines():
        line = line.strip()
        if not line:
            continue
        pid, _, cmd = line.partition(" ")
        cmds[pid] = cmd
    out, cur = [], None
    for line in sock_part.splitlines():
        if line.startswith(("UNCONN", "ESTAB")):
            f = line.split()
            pid = re.search(r"pid=(\d+)", line)
            ino = re.search(r"ino:(\d+)", line)
            cur = (pid.group(1) if pid else "", f[3] if len(f) > 3 else "", ino.group(1) if ino else "")
        elif "skmem:" in line and cur:
            d = re.search(r"\bd(\d+)", line)
            rb = re.search(r"\brb(\d+)", line)
            pid, local, ino = cur
            out.append((pid, label_of(cmds.get(pid, "")) if pid else "(沒有程式)", ino, local,
                        int(rb.group(1)) if rb else 0, int(d.group(1)) if d else 0))
            cur = None
    return out


def record(args):
    os.makedirs(args.out, exist_ok=True)
    containers = args.containers or default_containers()
    stop = {"v": False}

    def on_sig(*_):
        stop["v"] = True
    signal.signal(signal.SIGTERM, on_sig)
    signal.signal(signal.SIGINT, on_sig)
    fs = open(os.path.join(args.out, "snmp.csv"), "w", newline="")
    fi = open(os.path.join(args.out, "iface.csv"), "w", newline="")
    fk = open(os.path.join(args.out, "sockets.csv"), "w", newline="")
    ws, wi, wk = csv.writer(fs), csv.writer(fi), csv.writer(fk)
    ws.writerow(["t", "container", "in_datagrams", "rcvbuf_errors"])
    wi.writerow(["t", "container", "iface", "addr", "rx_bytes", "rx_packets", "tx_bytes", "tx_packets"])
    wk.writerow(["t", "container", "pid", "label", "inode", "local", "rb", "drops"])
    print(f"[udp_sampler] 取樣 {', '.join(containers)}，每 {args.interval:g} s，輸出 {args.out}", flush=True)
    n, t_end = 0, (time.time() + args.duration) if args.duration else None
    while not stop["v"] and (t_end is None or time.time() < t_end):
        t_next = time.time() + args.interval
        for c in containers:
            t = time.time()
            p = parse_probe(dexec(c, PROBE))
            if p:
                ws.writerow([f"{t:.2f}", c, p[0], p[1]])
                for row in p[2]:
                    wi.writerow([f"{t:.2f}", c, *row])
            if n % args.sock_every == 0:
                # ncrl：容器沒有 CAP_SYS_PTRACE，root 讀不到別的 uid 的 /proc/<pid>/fd，ss -p 對不到程式（2026-12-11）；
                # ROS 的程式都是 ncrl 跑的
                for row in parse_socks(dexec(c, SOCKS, user=args.sock_user)):
                    wk.writerow([f"{t:.2f}", c, *row])
        for f in (fs, fi, fk):
            f.flush()
        n += 1
        while not stop["v"] and time.time() < t_next:
            time.sleep(0.2)
    for f in (fs, fi, fk):
        f.close()
    print("[udp_sampler] 結束", flush=True)


# ---------------- 統計 ----------------

class Series:
    """key → 依時間排序的 [(t, 值…)]；at(t) 取 t 之前（含）最後一筆"""

    def __init__(self):
        self.d = defaultdict(list)

    def add(self, key, t, val):
        self.d[key].append((t, val))

    def at(self, key, t):
        rows = self.d.get(key) or []
        i = bisect.bisect_right([r[0] for r in rows], t)
        return rows[i - 1][1] if i else None

    def base(self, key, t):
        """時段的起點：t 之前（含）最後一筆；取樣比時段晚開始時用第一筆"""
        v = self.at(key, t)
        rows = self.d.get(key) or []
        return v if v is not None else (rows[0][1] if rows else None)


def load(out):
    snmp, iface, socks, labels = Series(), Series(), Series(), {}
    for r in csv.DictReader(open(os.path.join(out, "snmp.csv"))):
        snmp.add(r["container"], float(r["t"]), (int(r["in_datagrams"]), int(r["rcvbuf_errors"])))
    for r in csv.DictReader(open(os.path.join(out, "iface.csv"))):
        iface.add((r["container"], r["iface"], r["addr"]), float(r["t"]),
                  (int(r["rx_bytes"]), int(r["rx_packets"]), int(r["tx_bytes"]), int(r["tx_packets"])))
    path = os.path.join(out, "sockets.csv")
    if os.path.exists(path):
        for r in csv.DictReader(open(path)):
            k = (r["container"], r["inode"])
            socks.add(k, float(r["t"]), int(r["drops"]))
            if r["pid"] or k not in labels:
                labels[k] = (r["label"], r["local"], r["pid"])
    # 另外記的 inode → 程式（sockets.csv 對不到程式時用；2026-12-11 第一輪是 root 讀的，對不到）
    path = os.path.join(out, "inode_map.csv")
    if os.path.exists(path):
        for r in csv.DictReader(open(path)):
            k = (r["container"], r["inode"])
            if r["pid"] and (k not in labels or not labels[k][2]):
                labels[k] = (r["label"], r["local"], r["pid"])
    return snmp, iface, socks, labels


def delta(series, key, t0, t1):
    a, b = series.base(key, t0), series.at(key, t1)
    if b is None:
        return None
    if a is None:
        return None
    return tuple(y - x for x, y in zip(a, b)) if isinstance(b, tuple) else b - a


def window_stats(data, t0, t1):
    """一個時段的統計：{containers: {c: (Δin, Δrcvbuf)}, ifaces: [(c, iface, addr, rx MB/s, tx MB/s)], socks: [(drops, c, label, local)]}"""
    snmp, iface, socks, labels = data
    dur = max(t1 - t0, 1e-3)
    cont = {}
    for c in snmp.d:
        d = delta(snmp, c, t0, t1)
        if d is not None:
            cont[c] = d
    ifs = []
    for k in iface.d:
        d = delta(iface, k, t0, t1)
        if d is not None:
            ifs.append((k[0], k[1], k[2], d[0] / dur / 1e6, d[2] / dur / 1e6, d[1] / dur, d[3] / dur))
    sk = []
    for k in socks.d:
        b = socks.at(k, t1)
        if b is None:
            continue
        a = socks.at(k, t0) or 0
        if b - a > 0:
            lab, local, pid = labels[k]
            sk.append((b - a, k[0], lab, local, pid))
    sk.sort(reverse=True)
    return {"containers": cont, "ifaces": ifs, "socks": sk, "dur": dur}


def by_process(socks):
    agg = defaultdict(int)
    for drops, c, lab, _local, _pid in socks:
        agg[(c, lab)] += drops
    return sorted(((v, c, lab) for (c, lab), v in agg.items()), reverse=True)


def fmt_window(name, st, top=8):
    lines = [f"### {name}（{st['dur']:.0f} s）", "", "| 容器 | 收到的 UDP | 丟掉（RcvbufErrors） | 比例 |", "|---|---|---|---|"]
    for c in sorted(st["containers"]):
        i, e = st["containers"][c]
        lines.append(f"| {c} | {i} | {e} | {100.0 * e / max(i + e, 1):.2f} % |")
    lines += ["", "| 容器 | 網卡 | 位址 | 收 MB/s | 送 MB/s | 收 封包/s | 送 封包/s |", "|---|---|---|---|---|---|---|"]
    for c, n, a, rx, tx, rxp, txp in sorted(st["ifaces"]):
        if rx + tx < 0.001:
            continue
        lines.append(f"| {c} | {n} | {a} | {rx:.2f} | {tx:.2f} | {rxp:.0f} | {txp:.0f} |")
    procs = by_process(st["socks"])
    lines += ["", "丟包的程式（socket 的 skmem d，依程式加總）：" + ("沒有" if not procs else "")]
    for v, c, lab in procs[:top]:
        lines.append(f"- {c}：{lab} {v}")
    return "\n".join(lines) + "\n"


def report(args):
    data = load(args.out)
    wins = [(r[0], float(r[1]), float(r[2])) for r in csv.reader(open(args.windows)) if len(r) >= 3 and r[0] != "name"]
    text = "".join(fmt_window(n, window_stats(data, t0, t1)) + "\n" for n, t0, t1 in wins)
    if args.md:
        with open(args.md, "w", encoding="utf-8") as f:
            f.write(text)
    print(text)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("out")
    r.add_argument("--containers", nargs="*")
    r.add_argument("--interval", type=float, default=5.0)
    r.add_argument("--sock-every", type=int, default=2)
    r.add_argument("--duration", type=float, default=0.0)
    r.add_argument("--sock-user", default="ncrl")
    p = sub.add_parser("report")
    p.add_argument("out")
    p.add_argument("--windows", required=True)
    p.add_argument("--md")
    a = ap.parse_args()
    (record if a.cmd == "record" else report)(a)


if __name__ == "__main__":
    sys.exit(main())
