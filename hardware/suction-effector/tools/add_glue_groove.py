"""
インペラの軸穴に、接着剤が入る溝とため池を付ける（hardware/suction-effector で実行）
    pip install trimesh manifold3d numpy matplotlib
    python tools/add_glue_groove.py

ファンを回していると、軸の熱と摩擦で PLA の軸穴が柔らかくなり、インペラが抜けることがあった。
圧入だけに頼らず、軸と軸穴の間に接着剤が残るようにする。

元にする形: robosweep_impeller_d1.5.stl（軸穴 Φ1.5、ハブ Φ5、高さ 8.5mm。z=0 が羽根の先＝印刷の台の側、
z=8.5 がハブの上端＝モーターの側。軸はモーターの側から差し込む）

足す形
  - 軸に沿った溝 3 本（120° おき、幅 0.6mm、軸の中心から 1.2mm まで＝Φ2.4）
    z=0 から z=7.5 まで。上の 1mm は溝なし（Φ1.5 のまま）にして、接着剤がモーター側へ
    しみ出して軸受けに入らないようにする。軸に触れる面は溝の間の 3 か所で、圧入の向きはそろう。
  - 軸先の側（z=0、羽根の側）のため池: Φ2.6、深さ 2.0mm。ここから接着剤を流し込むと、
    溝を伝って軸先のまわりに入る。
  ハブの壁は、溝の所で 1.3mm、ため池の所で 1.2mm 残る。

出力: robosweep_impeller_d1.5_glue.stl、images/impeller_glue.png
"""
import numpy as np
import trimesh
from trimesh.creation import box, cylinder

SRC = "robosweep_impeller_d1.5.stl"
OUT = "robosweep_impeller_d1.5_glue.stl"

HUB_TOP = 8.5        # ハブの上端（モーターの側）
GROOVE_N = 3         # 溝の数（つり合いのため等間隔）
GROOVE_W = 0.6       # 溝の幅
GROOVE_R = 1.2       # 溝の底の半径（軸の中心から）
GROOVE_TOP = 7.5     # 溝の上端（ハブの上端から 1mm 下で止める）
WELL_D = 2.6         # ため池の直径
WELL_DEPTH = 2.0     # ため池の深さ（z=0 から）


def build():
    imp = trimesh.load(SRC)
    cuts = []
    for i in range(GROOVE_N):
        g = box(extents=[GROOVE_R, GROOVE_W, GROOVE_TOP + 1.0])
        # 中心から GROOVE_R までの板（軸穴の中から外へ）
        g.apply_translation([GROOVE_R / 2, 0, (GROOVE_TOP + 1.0) / 2 - 1.0])
        g.apply_transform(trimesh.transformations.rotation_matrix(2 * np.pi * i / GROOVE_N, [0, 0, 1]))
        cuts.append(g)
    well = cylinder(radius=WELL_D / 2, height=WELL_DEPTH + 1.0, sections=64)
    well.apply_translation([0, 0, (WELL_DEPTH + 1.0) / 2 - 1.0])
    cuts.append(well)
    out = trimesh.boolean.difference([imp] + cuts, engine="manifold")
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
    axes[0].plot([0, 0], [HUB_TOP + 2.5, 3.5], color="#d62728", lw=3, label="モーターの軸 Φ1.2（上から差し込む。軸先の高さは軸の長さで変わる）")
    axes[0].annotate("ため池 Φ2.6 深さ 2mm\n（ここから接着剤を入れる）", xy=(-1.3, 1.0), xytext=(-9, -2.2),
                     arrowprops=dict(arrowstyle="->"), fontsize=10)
    axes[0].annotate("溝（Φ2.4 まで）\nz=0〜7.5", xy=(1.2, 5.0), xytext=(4, 6.5), arrowprops=dict(arrowstyle="->"), fontsize=10)
    axes[0].annotate("上の 1mm は溝なし\n（モーター側へしみ出さない）", xy=(0.75, 8.0), xytext=(4, 10.0),
                     arrowprops=dict(arrowstyle="->"), fontsize=10)
    axes[0].set_xlim(-10, 10)
    axes[0].set_ylim(-3.5, 11.5)
    axes[0].set_aspect("equal")
    axes[0].legend(loc="upper left", fontsize=9)
    axes[0].set_title("ハブの断面（上 = モーターの側、下 = 羽根の側）")
    # 横の断面（z=4）
    seg = mesh_plane(out, plane_normal=[0, 0, 1], plane_origin=[0, 0, 4.0])
    axes[1].add_collection(LineCollection([[(s[0, 0], s[0, 1]), (s[1, 0], s[1, 1])] for s in seg], colors="#1f77b4", lw=1.6))
    axes[1].add_patch(plt.Circle((0, 0), 0.6, color="#d62728", alpha=0.6))
    axes[1].set_xlim(-4, 4)
    axes[1].set_ylim(-4, 4)
    axes[1].set_aspect("equal")
    axes[1].set_title("ハブの輪切り（z=4mm）: 赤 = 軸、溝 3 本に接着剤が入る")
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
