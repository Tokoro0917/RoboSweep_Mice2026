"""
インペラのハブの端面（羽根の側＝軸先の側）に、軸穴のまわりの輪の溝を付ける（hardware/suction-effector で実行）
    pip install trimesh manifold3d numpy matplotlib
    python tools/add_glue_groove.py

ファンを回していると、軸の熱と摩擦で PLA の軸穴が柔らかくなり、インペラが抜けることがあった。
軸先の側の端面に輪の溝を作り、そこに接着剤をためて軸先を固める。

元にする形: robosweep_impeller_d1.5.stl（軸穴 Φ1.5、ハブ Φ5、高さ 8.5mm。z=0 が羽根の先＝印刷の台の側、
z=8.5 がハブの上端＝モーターの側。軸はモーターの側から差し込む）

足す形
  - 輪の溝: 内径 Φ2.6、外径 Φ4.0、深さ 2.0mm（z=0 から）。
    軸穴のまわりに細い筒（Φ1.5〜Φ2.6、壁 0.55mm）が残り、その外に接着剤がたまる。
    溝の外の壁は 0.5mm。
  軸穴そのもの（Φ1.5）は変えない。

出力: robosweep_impeller_d1.5_glue.stl、images/impeller_glue.png
"""
import numpy as np
import trimesh
from trimesh.creation import cylinder

SRC = "robosweep_impeller_d1.5.stl"
OUT = "robosweep_impeller_d1.5_glue.stl"

HUB_TOP = 8.5        # ハブの上端（モーターの側）
RING_IN = 2.6        # 輪の溝の内径（軸穴のまわりに残る筒の外径）
RING_OUT = 4.0       # 輪の溝の外径（ハブは Φ5）
RING_DEPTH = 2.0     # 輪の溝の深さ（z=0 から）


def build():
    imp = trimesh.load(SRC)
    h = RING_DEPTH + 1.0
    outer = cylinder(radius=RING_OUT / 2, height=h, sections=96)
    inner = cylinder(radius=RING_IN / 2, height=h + 1.0, sections=96)
    ring = trimesh.boolean.difference([outer, inner], engine="manifold")
    ring.apply_translation([0, 0, h / 2 - 1.0])        # z: -1 .. RING_DEPTH
    out = trimesh.boolean.difference([imp, ring], engine="manifold")
    return imp, out


def render(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.collections import LineCollection
    from trimesh.intersections import mesh_plane
    for f in ("IPAGothic", "IPAexGothic", "Noto Sans CJK JP"):
        if any(f in x.name for x in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = f
            break
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.6))
    # 縦の断面（溝 1 本を通る面）
    seg = mesh_plane(out, plane_normal=[0, 1, 0], plane_origin=[0, 0, 0])
    axes[0].add_collection(LineCollection([[(s[0, 0], s[0, 2]), (s[1, 0], s[1, 2])] for s in seg], colors="#1f77b4", lw=1.6))
    axes[0].plot([0, 0], [HUB_TOP + 2.5, 3.5], color="#d62728", lw=3, label="モーターの軸 Φ1.2（上から）")
    axes[0].annotate("輪の溝 Φ2.6〜Φ4.0 深さ 2mm\n（ここに接着剤を入れる）", xy=(-1.65, 1.0), xytext=(-9.5, -2.6),
                     arrowprops=dict(arrowstyle="->"), fontsize=10)
    axes[0].annotate("軸穴 Φ1.5（変えない）", xy=(0.75, 5.0), xytext=(4, 9.5), arrowprops=dict(arrowstyle="->"), fontsize=10)
    axes[0].set_xlim(-10, 10)
    axes[0].set_ylim(-3.5, 11.5)
    axes[0].set_aspect("equal")
    axes[0].legend(loc="upper left", fontsize=9)
    axes[0].set_title("ハブの断面（上 = モーターの側、下 = 羽根の側）")
    # 横の断面（z=1）
    seg = mesh_plane(out, plane_normal=[0, 0, 1], plane_origin=[0, 0, 1.0])
    axes[1].add_collection(LineCollection([[(s[0, 0], s[0, 1]), (s[1, 0], s[1, 1])] for s in seg], colors="#1f77b4", lw=1.6))
    axes[1].add_patch(plt.Circle((0, 0), 0.6, color="#d62728", alpha=0.6))
    axes[1].set_xlim(-4, 4)
    axes[1].set_ylim(-4, 4)
    axes[1].set_aspect("equal")
    axes[1].set_title("ハブの輪切り（z=1mm）: 赤 = 軸、輪の溝に接着剤が入る")
    fig.tight_layout()
    fig.savefig("images/impeller_glue.png", dpi=120)


def main():
    imp, out = build()
    out.export(OUT)
    ok = trimesh.load(OUT).is_volume
    print(f"{OUT}: 閉じた形 {ok}、大きさ {(out.bounds[1] - out.bounds[0]).round(2).tolist()}、"
          f"削った体積 {imp.volume - out.volume:.2f}mm3、重心のずれ {np.linalg.norm(out.center_mass[:2]):.4f}mm")
    assert ok
    render(out)
    print("images/impeller_glue.png")


if __name__ == "__main__":
    main()
