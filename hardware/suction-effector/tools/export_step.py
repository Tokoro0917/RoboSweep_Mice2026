"""
吸着ユニットとインペラを、なめらかな STEP（平面・円筒・円弧・なめらかな曲線の面）で作り直す
（hardware/suction-effector で実行）
    pip install cadquery trimesh manifold3d numpy shapely
    python tools/export_step.py

元の STL は三角形でできているので、STL から寸法を測って CadQuery で形を引き直す。向きは印刷用の STL と同じ。
  - 下の部品・浅いカップ 2 つ: 回転体。STL を軸を通る面で切った断面を、直線となめらかな曲線（スプライン）で
    なぞり直して回す
  - 上の部品（はめ込み）: 回転体（スカート・インペラ室の壁・天井・モーターのボス）に、
    スリット 6 本（幅 9mm、高さ 7〜13mm）と取り付けアーム（幅 10mm、厚さ 3mm、M3 穴 2 つ）を足す
  - インペラ（くぼみ付き）: ハブ Φ5・円板 Φ30・羽根 8 枚。羽根は robosweep_impeller_d1.5.stl の輪切りの形を
    なぞり直して、高さ 6mm 伸ばす。軸穴 Φ1.5、羽根の側に接着剤のくぼみ Φ4・深さ 2mm
最後に、STL と体積・大きさ、重ねたときのずれ（STL にしかない体積・STEP にしかない体積）を比べる。
（元の上の部品の STL には、インペラ室の床の高さ（z = 6mm、半径 9〜16.5mm）に厚さ 0 の余分な面がある。STEP には入れない）
"""
import math
import os

import cadquery as cq
import numpy as np
import trimesh
from shapely.geometry import box as sbox
from shapely.ops import unary_union

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def stl(name):
    return trimesh.load(os.path.join(HERE, name))


def half_section(m, ang=0.0):
    """軸（z）を通る面で切った断面のうち、r > 0 の側。(r, z) の多角形"""
    d = np.array([math.cos(ang), math.sin(ang), 0.0])
    nrm = np.array([-math.sin(ang), math.cos(ang), 0.0])
    s = m.section(plane_origin=[0, 0, 0], plane_normal=nrm)
    T = np.eye(4); T[:3, 0] = d; T[:3, 1] = [0, 0, 1]; T[:3, 2] = nrm
    p2, _ = s.to_2D(to_2D=np.linalg.inv(T))
    g = unary_union(p2.polygons_full).intersection(sbox(0, -100, 300, 300))
    return max(getattr(g, "geoms", [g]), key=lambda x: x.area)


def dedupe(pts, tol=0.05):
    out = [pts[0]]
    for p in pts[1:]:
        if np.linalg.norm(p - out[-1]) > tol:
            out.append(p)
    if np.linalg.norm(out[0] - out[-1]) <= tol:
        out.pop()
    return np.array(out)


def drop_collinear(pts, tol=1e-3):
    """一直線に並んだ点と、行って戻るだけのとげ（厚さ 0 の部分）を取り除く"""
    pts = list(pts)
    changed = True
    while changed:
        changed = False
        n = len(pts)
        for i in range(n):
            a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
            u, v = b - a, c - b
            cross = abs(u[0] * v[1] - u[1] * v[0]) / (np.linalg.norm(u) * np.linalg.norm(v))
            if cross <= tol:
                pts.pop(i)
                changed = True
                break
    return np.array(pts)


def wire_on(wp, pts, corner_deg=20.0, long_seg=2.5):
    """閉じた点列を、角（曲がりが大きい所）と長い辺は直線、細かい点が続く所はスプラインでつなぐ"""
    pts = drop_collinear(dedupe(np.asarray(pts, float)))
    n = len(pts)

    def turn(i):
        a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
        u, v = b - a, c - b
        return math.degrees(math.acos(np.clip(np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v)), -1, 1)))

    seglen = [np.linalg.norm(pts[(i + 1) % n] - pts[i]) for i in range(n)]
    # i が「区切り」= 角、または前後どちらかが長い辺
    brk = [turn(i) > corner_deg or seglen[i] > long_seg or seglen[i - 1] > long_seg for i in range(n)]
    s = brk.index(True)
    order = [(s + k) % n for k in range(n)] + [s]
    wp = wp.moveTo(*pts[s])
    run = [pts[s]]
    for idx in order[1:]:
        run.append(pts[idx])
        if brk[idx]:
            if len(run) == 2:
                wp = wp.lineTo(*run[1])
            else:
                wp = wp.spline([tuple(p) for p in run[1:]], includeCurrent=True)
            run = [pts[idx]]
    return wp.close()


def revolve_profile(prof):
    wp = wire_on(cq.Workplane("XZ"), np.array(prof.exterior.coords)[:-1])
    return wp.revolve(360, (0, 0, 0), (0, 1, 0))


# ---------------- 下の部品・浅いカップ ----------------
def axisym(name):
    return revolve_profile(half_section(stl(name + ".stl"))), name


# ---------------- 上の部品（はめ込み） ----------------
def upper():
    name = "robosweep_effector_upper_fit-0.1"
    prof = half_section(stl(name + ".stl"), math.radians(30))     # スリットもアームもない向き
    body = revolve_profile(prof)
    # 取り付けアーム（+x の向き）
    arm = cq.Workplane().box(46.62 - 10.0, 10.0, 3.0, centered=(False, True, False)).translate((10.0, 0, 13.4))
    body = body.union(arm)
    # インペラ室（アームが中にはみ出さないように切り直す）
    body = body.cut(cq.Workplane().circle(16.55).extrude(10.0).translate((0, 0, 6.0)))
    # スリット 6 本（幅 9mm、z = 7〜13、0° から 60° おき）
    for k in range(6):
        slit = (cq.Workplane().box(10.0, 9.0, 6.0, centered=(False, True, False))
                .translate((14.0, 0, 7.0)).rotate((0, 0, 0), (0, 0, 1), 60 * k))
        body = body.cut(slit)
    for x in (26.62, 42.62):
        body = body.cut(cq.Workplane().circle(1.7).extrude(10).translate((x, 0, 10.0)))
    return body, name


# ---------------- インペラ ----------------
def impeller():
    name = "robosweep_impeller_d1.5_glue"
    m = stl("robosweep_impeller_d1.5.stl")
    s = m.section(plane_origin=[0, 0, 3.0], plane_normal=[0, 0, 1])
    p2, _ = s.to_2D(to_2D=np.eye(4))
    blades = sorted([g for g in p2.polygons_full if 5 < g.area < 20], key=lambda g: math.atan2(g.centroid.y, g.centroid.x))
    b0 = blades[0]
    ang0 = math.atan2(b0.centroid.y, b0.centroid.x)
    blade = wire_on(cq.Workplane("XY"), np.array(b0.exterior.coords)[:-1], corner_deg=30.0).extrude(6.0)
    body = cq.Workplane().circle(15.0).extrude(1.0).translate((0, 0, 6.0))            # 円板 z = 6〜7
    body = body.union(cq.Workplane().circle(2.5).extrude(8.5))                         # ハブ z = 0〜8.5
    for k in range(8):
        body = body.union(blade.rotate((0, 0, 0), (0, 0, 1), 45 * k))
    body = body.cut(cq.Workplane().circle(0.75).extrude(20).translate((0, 0, -5)))     # 軸穴 Φ1.5
    body = body.cut(cq.Workplane().circle(2.0).extrude(3.0).translate((0, 0, -1.0)))   # 接着剤のくぼみ Φ4、深さ 2
    return body, name


def compare(wp, name):
    out = os.path.join(HERE, name + ".step")
    cq.exporters.export(wp, out)
    sol = wp.val()
    if not os.path.exists(os.path.join(HERE, name + ".stl")):
        print(f"{name}.step: 正しい立体 {sol.isValid()}  面 {len(sol.Faces())}  体積 {sol.Volume():.1f}（比べる STL がないので比べない）")
        return
    ref = stl(name + ".stl")
    tmp = out + ".tmp.stl"
    cq.exporters.export(wp, tmp, tolerance=0.01, angularTolerance=0.05)
    mine = trimesh.load(tmp); os.remove(tmp)
    only_ref = trimesh.boolean.difference([ref, mine], engine="manifold").volume
    only_mine = trimesh.boolean.difference([mine, ref], engine="manifold").volume
    bb = sol.BoundingBox()
    print(f"{name}.step: 正しい立体 {sol.isValid()}  面 {len(sol.Faces())}  体積 {sol.Volume():.1f}（STL {ref.volume:.1f}）  "
          f"大きさ {bb.xlen:.2f}×{bb.ylen:.2f}×{bb.zlen:.2f}（STL {'×'.join(f'{v:.2f}' for v in ref.extents)}）  "
          f"ずれ: STL だけ {only_ref:.1f} / STEP だけ {only_mine:.1f} mm3")


def main():
    for f in (lambda: axisym("robosweep_effector_lower"),
              lambda: axisym("robosweep_effector_lower_cup1"),
              lambda: axisym("robosweep_effector_lower_cup2"),
              upper, impeller):
        wp, name = f()
        compare(wp, name)


if __name__ == "__main__":
    main()
