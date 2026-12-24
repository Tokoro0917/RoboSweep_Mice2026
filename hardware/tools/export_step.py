"""
寸法から作った部品を、なめらかな STEP（平面・円筒・円弧の面）で書き出す（hardware で実行）
    pip install cadquery trimesh manifold3d numpy shapely
    python tools/export_step.py

STL を作るスクリプトと同じ寸法を読み込み、CadQuery で形を作り直す。向きは印刷用の STL と同じ。
  battery-case/battery_case.step       （tools/make_battery_case.py の寸法）
  camera-mount/camera_mount.step       （tools/make_camera_mount.py の寸法）
  suction-effector/robosweep_bracket.step（tools/make_bracket.py の寸法と姿勢）
最後に、STL と体積を比べて、同じ形になっているかを確かめる。
"""
import importlib.util
import math
import os
import sys

import cadquery as cq
import numpy as np
import trimesh
from shapely.geometry import MultiPoint

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.dirname(HERE)


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HW, path))
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(os.path.join(HW, path)))
    spec.loader.exec_module(mod)
    return mod


def box(ext, center):
    ext = np.asarray(ext, float); c = np.asarray(center, float)
    return cq.Workplane().add(cq.Solid.makeBox(*ext, cq.Vector(*(c - ext / 2))))


def zcyl(r, h, center):
    c = np.asarray(center, float)
    return cq.Workplane().add(cq.Solid.makeCylinder(r, h, cq.Vector(c[0], c[1], c[2] - h / 2), cq.Vector(0, 0, 1)))


def to_print(wp):
    bb = wp.val().BoundingBox()
    return wp.translate((-bb.xmin, -bb.ymin, -bb.zmin))


# ---------------- バッテリーケース ----------------
def battery_case():
    B = load("battery-case/tools/make_battery_case.py", "bc")
    inner = np.array([B.BAT[0] + 2 * B.GAP, B.BAT[1] + 2 * B.GAP, B.BAT[2] + 2 * B.GAP])
    outer = inner + np.array([2 * B.WALL, 2 * B.WALL, B.FLOOR + B.WALL])
    y0 = B.BOX_REAR_Y; cy = y0 + outer[1] / 2; cx = B.CENTER_X; z0 = B.BOARD_TOP
    m = box(outer, [cx, cy, z0 + outer[2] / 2])
    ear_y0, ear_y1 = -59.75, -42.43
    ear_y1 = max(ear_y1, min(y0 + outer[1], ear_y1))
    for hx in (-42.62, 35.58):
        x0 = hx - 4.0 if hx < cx else cx + outer[0] / 2 - B.LINK_W
        x1 = cx - outer[0] / 2 + B.LINK_W if hx < cx else hx + 4.0
        m = m.union(box([x1 - x0, ear_y1 - ear_y0, B.EAR_T], [(x0 + x1) / 2, (ear_y0 + ear_y1) / 2, z0 + B.EAR_T / 2]))
    if y0 > ear_y1:
        for sx0, sx1 in ((B.SCREW_L + B.SCREW_CLEAR, cx - outer[0] / 2 + B.LINK_W),
                         (cx + outer[0] / 2 - B.LINK_W, B.SCREW_R - B.SCREW_CLEAR)):
            m = m.union(box([sx1 - sx0, y0 - ear_y1 + 1.0, B.EAR_T],
                            [(sx0 + sx1) / 2, (ear_y1 - 0.5 + y0 + 0.5) / 2, z0 + B.EAR_T / 2]))
    for xr in (cx - outer[0] / 2 + B.WALL / 2, cx + outer[0] / 2 - B.WALL / 2):
        m = m.union(box([B.WALL, y0 - ear_y0 + B.WALL, B.RAIL_H], [xr, (ear_y0 + y0 + B.WALL) / 2, z0 + B.RAIL_H / 2]))
    m = m.cut(box([inner[0] + B.WALL + 1, inner[1], inner[2]], [cx + (B.WALL + 1) / 2, cy, z0 + B.FLOOR + inner[2] / 2]))
    for hx, hy in B.HOLES:
        m = m.cut(zcyl(B.HOLE_D / 2, 20, [hx, hy, z0]))
    m = m.cut(box([inner[0] - B.TOP_LEDGE + B.WALL + 1, inner[1] - 2 * B.TOP_LEDGE, B.WALL * 3],
                  [cx + B.TOP_LEDGE / 2 + (B.WALL + 1) / 2, cy, z0 + outer[2]]))
    m = m.union(box([B.WALL, inner[1] - 4, B.LIP], [cx + outer[0] / 2 - B.WALL / 2, cy, z0 + B.FLOOR + B.LIP / 2]))
    return to_print(m), "battery-case/battery_case"


# ---------------- カメラ台 ----------------
def camera_mount():
    C = load("camera-mount/tools/make_camera_mount.py", "cm")
    hole = C.CAM_W + C.CAM_FIT; outer = hole + 2 * C.WALL
    m = box([C.PLATE_W, C.PLATE_L, C.PLATE_T], [0, 0, C.PLATE_T / 2])
    m = m.union(box([outer, outer, C.CAM_DEPTH], [0, 0, C.PLATE_T + C.CAM_DEPTH / 2]))
    m = m.cut(box([hole, hole, C.CAM_DEPTH + 0.01], [0, 0, C.PLATE_T + C.CAM_DEPTH / 2 + 0.005]))
    m = m.cut(box([C.FPC_W, C.WALL + 1.0, C.CAM_DEPTH + 0.01], [0, -(hole / 2 + C.WALL / 2), C.PLATE_T + C.CAM_DEPTH / 2 + 0.005]))
    return to_print(m), "camera-mount/camera_mount"


# ---------------- 取り付け金具 ----------------
def hull_wire(pts_rect, center, r):
    """長方形の角と円の凸包を、直線と円弧でつないだ輪郭（(y, z) の点の列と円弧）にする"""
    N = 7200
    circ = [(center[0] + r * math.cos(2 * math.pi * k / N), center[1] + r * math.sin(2 * math.pi * k / N)) for k in range(N)]
    hull = list(MultiPoint(list(map(tuple, pts_rect)) + circ).convex_hull.exterior.coords)[:-1]
    on_c = [abs(math.hypot(p[0] - center[0], p[1] - center[1]) - r) < 1e-6 for p in hull]
    # 円の上でない点から始める
    s = on_c.index(False); hull = hull[s:] + hull[:s]; on_c = on_c[s:] + on_c[:s]
    segs = []; i = 0; n = len(hull)
    while i < n:
        if on_c[i]:
            j = i
            while j + 1 < n and on_c[j + 1]:
                j += 1
            segs.append(("arc", hull[i], hull[(i + j) // 2], hull[j])); i = j + 1
        else:
            segs.append(("pt", hull[i])); i += 1
    return segs


def bracket():
    K = load("suction-effector/tools/make_bracket.py", "br")
    err, yb, j2, inner, n, back, seat = K.pose()

    def q(v, w):
        return inner + v * back + w * n

    bar = [q(K.FOOT_V + K.BAR[0], 0), q(K.FOOT_V + K.BAR[1], 0), q(K.FOOT_V + K.BAR[1], K.BASE_T), q(K.FOOT_V + K.BAR[0], K.BASE_T)]
    tongue = [q(K.TONGUE_V[0], 0), q(K.TONGUE_V[1], 0), q(K.TONGUE_V[1], K.BASE_T), q(K.TONGUE_V[0], K.BASE_T)]
    segs = hull_wire(bar, j2, K.HORN_DISC_R)

    def plate(x0, x1):
        wp = cq.Workplane("YZ", origin=(x0, 0, 0))
        pts = []
        for s in segs:
            pts.append(s[1])
        wp = wp.moveTo(*segs[0][1])
        for k, s in enumerate(segs):
            if k == 0 and s[0] == "pt":
                continue
            if s[0] == "pt":
                wp = wp.lineTo(*s[1])
            else:
                wp = wp.lineTo(*s[1]).threePointArc(s[2], s[3])
        return wp.close().extrude(x1 - x0)

    def prism(poly, x0, x1):
        return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline([tuple(p) for p in poly]).close().extrude(x1 - x0)

    xl, xr = K.HORN_FACE_L - K.PLATE_T, K.HORN_FACE_R + K.PLATE_T
    m = plate(K.HORN_FACE_R, xr).union(plate(xl, K.HORN_FACE_L))
    m = m.union(prism(bar, xl, xr))
    m = m.union(prism(tongue, K.EFFECTOR_X - K.TONGUE_W / 2, K.EFFECTOR_X + K.TONGUE_W / 2))
    span = 4 * K.PLATE_T + abs(K.HORN_FACE_R - K.HORN_FACE_L) + 10
    xmid = (K.HORN_FACE_R + K.HORN_FACE_L) / 2

    def xcyl(d, y, z):
        return cq.Workplane().add(cq.Solid.makeCylinder(d / 2, span, cq.Vector(xmid - span / 2, y, z), cq.Vector(1, 0, 0)))
    m = m.cut(xcyl(K.CENTER_HOLE, *j2))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        m = m.cut(xcyl(K.M2_HOLE, j2[0] + K.HORN_HOLE_R * math.cos(a), j2[1] + K.HORN_HOLE_R * math.sin(a)))
    for v in (0.0, K.BOLT_OUT - K.BOLT_IN):
        p = q(v, 0)
        d = cq.Vector(0, n[0], n[1])
        base = cq.Vector(K.EFFECTOR_X, p[0], p[1]) - d * 10
        m = m.cut(cq.Workplane().add(cq.Solid.makeCylinder(K.M3_HOLE / 2, 20, base, d)))
    ang = math.degrees(math.atan2(n[0], n[1]))
    m = m.rotate((0, 0, 0), (1, 0, 0), ang)
    return to_print(m), "suction-effector/robosweep_bracket"


def main():
    for f in (battery_case, camera_mount, bracket):
        wp, path = f()
        out = os.path.join(HW, path + ".step")
        cq.exporters.export(wp, out)
        sol = wp.val()
        stl = trimesh.load(os.path.join(HW, path + ".stl"))
        bb = sol.BoundingBox()
        print(f"{path}.step: 正しい立体 {sol.isValid()}  面の数 {len(sol.Faces())}  "
              f"体積 {sol.Volume():.1f}mm3（STL {stl.volume:.1f}）  大きさ {bb.xlen:.1f} × {bb.ylen:.1f} × {bb.zlen:.1f}"
              f"（STL {' × '.join(f'{v:.1f}' for v in stl.extents)}）")


if __name__ == "__main__":
    main()
