#!/usr/bin/env python3
"""無人機外觀縮小（2026-12-13，8F 室內情境，docs/sim_8f_plan.md）

PX4 的 x500_base（機身、馬達座、螺旋槳的 visual）→ 同名的副本：visual 與 collision 的 mesh <scale>、box／cylinder 的尺寸、位置
都乘上 k；螺旋槳這種掛在別的 link 上的，再往機身中心拉 (k − 1) × link 的位置。質量、慣量、馬達的位置與推力都不動，
飛起來還是 x500（真的縮成小飛機要重調 PX4，不划算）。2026-12-15 起碰撞也縮（原本只縮 visual），螺旋槳的碰撞拿掉。mesh 檔不複製，用 file:// 指回 PX4 的原檔。
用法（sim 容器，px4_sitl.sh 在 UAV_VISUAL_SCALE 有設時呼叫）：
  python3 scale_model_visuals.py <PX4 的 models 目錄> <輸出目錄> <k>
輸出 <輸出目錄>/x500_base/{model.sdf, model.config}；把 <輸出目錄> 放在 GZ_SIM_RESOURCE_PATH 最前面就會用它
"""
import os
import sys
import xml.etree.ElementTree as ET


def vec(text):
    return [float(v) for v in (text or "").split()]


def fmt(vals):
    return " ".join(f"{v:.6g}" for v in vals)


def main():
    src_models, out_dir, k = sys.argv[1], sys.argv[2], float(sys.argv[3])
    src = os.path.join(src_models, "x500_base")
    tree = ET.parse(os.path.join(src, "model.sdf"))
    root = tree.getroot()
    for link in root.iter("link"):
        lp = link.find("pose")
        link_xyz = vec(lp.text)[:3] if lp is not None and lp.text else [0.0, 0.0, 0.0]
        # 2026-12-15：碰撞也一起縮（使用者：室內改用 250 級）。原本只縮 visual，碰撞照 x500（機身方塊 0.35 m，
        # 螺旋槳也有碰撞、外緣離中心約 0.39 m），8F 離牆 0.3 m 繞過大廳柱子時撞上、翻機（20261215_140055、141743）。
        # 螺旋槳的碰撞掛在會轉的 rotor link 上：往機身中心挪會繞著馬達軸轉一圈、掃的範圍不對 → 拿掉（只留機身與腳架）
        if any(abs(v) > 1e-9 for v in link_xyz):
            for c in link.findall("collision"):
                link.remove(c)
        for visual in link.findall("visual") + link.findall("collision"):
            vp = visual.find("pose")
            if vp is None:
                vp = ET.SubElement(visual, "pose")
                vp.text = "0 0 0 0 0 0"
            p = vec(vp.text) + [0.0] * 6
            xyz = [p[i] * k + link_xyz[i] * (k - 1.0) for i in range(3)]
            vp.text = fmt(xyz + p[3:6])
            geo = visual.find("geometry")
            if geo is None:
                continue
            for mesh in geo.iter("mesh"):
                sc = mesh.find("scale")
                s = vec(sc.text) if sc is not None else [1.0, 1.0, 1.0]
                if sc is None:
                    sc = ET.SubElement(mesh, "scale")
                sc.text = fmt([v * k for v in s])
                uri = mesh.find("uri")
                if uri is not None and uri.text and uri.text.startswith("model://x500_base/"):
                    uri.text = "file://" + os.path.join(src, uri.text[len("model://x500_base/"):])
            for box in geo.iter("box"):
                size = box.find("size")
                size.text = fmt([v * k for v in vec(size.text)])
            for cyl in geo.iter("cylinder"):
                for tag in ("radius", "length"):
                    e = cyl.find(tag)
                    if e is not None:
                        e.text = fmt([float(e.text) * k])
    dst = os.path.join(out_dir, "x500_base")
    os.makedirs(dst, exist_ok=True)
    tree.write(os.path.join(dst, "model.sdf"), encoding="utf-8", xml_declaration=True)
    cfg = os.path.join(src, "model.config")
    with open(cfg, encoding="utf-8") as f:
        open(os.path.join(dst, "model.config"), "w", encoding="utf-8").write(f.read())
    print(f"x500_base 外觀與碰撞 × {k:g} → {dst}")


if __name__ == "__main__":
    main()
