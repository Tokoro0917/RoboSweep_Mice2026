"""
ねじで止めるカメラの台（下向き 10°）を作る（hardware/camera-mount で実行）
    pip install cadquery numpy trimesh
    python tools/make_camera_mount_screw.py

付け方
  サーボ1（根元のサーボ）の下の面（腕を前に伸ばしたとき下を向く面）に当て、両側の耳を「サーボ連結部品」の外側に重ねる。
  耳の穴は、連結部品の下の列の、サーボ1 の前の側の穴（サーボ2 に近いほう）と同じ位置。
  そこのねじを、耳の厚さ（1.3mm）だけ長いものに替えて、連結部品と一緒に止める（左右で 2 本）。
  台の上の面がサーボ1 の下の面に当たるので、2 本でも回らない（気になるときは、上の面に両面テープも貼る）。
  サーボ1 の後ろの側の穴は使わない（ホーンとステーに近く、耳が当たる）。

  サーボ2 の下に付けないのは、ボールをつかむ姿勢で、吸着ユニットの金具の板がサーボ2 の下 4〜6mm まで来るから
  （カメラが入らない）。サーボ1 の下は、腕をどう動かしても 10mm 以上あく。

形
  - 上の面（サーボと連結部品に当たる面）は平ら
  - 下の面はカメラの面で、腕を前に伸ばしたとき、腕の根元の側へ 10° 傾いている
    （見回す姿勢で、カメラが今より 10° 下を向く。1 区画先のボールが画像に収まる）
  - カメラ（8.5 × 8.5mm の基板）を入れる穴と、ケーブルの溝（腕の根元の側へ出す）
  印刷の向き: カメラの面（下の面）を台に置く。耳は上を向く（サポートなし）

座標は機体全体の STEP（hardware/cad/Mice_Sweep_full.step）と同じ（腕を前に伸ばした姿勢）。
"""
import math
import cadquery as cq

# ---- サーボ1 と連結部品（全体の STEP から） ----
SERVO_FACE_Z = 59.3            # サーボ1 の下の面
LINK_X = (-16.27, 8.73)        # 連結部品の外側の面（-x 側, +x 側）
LINK_HOLES = [(44.15, 60.6)]  # 連結部品の下の列の、サーボ1 の前の側の穴 (y, z)
BODY_X = (-13.27, 5.73)        # 連結部品の内側の面（この間にサーボの本体）

# ---- 台 ----
TILT_DEG = 10.0                # カメラを下に向ける角度
CAM_X, CAM_Y = -1.45, 38.9     # カメラの中心（サーボ1 の下の面の真ん中あたり）
Y0, Y1 = 31.4, 45.6            # 台の前後の範囲（y）。前の端はサーボ1 の前の端
T_MIN = 2.45                   # 薄い側（根元の側の端）の板の厚さ。カメラの穴の底が 1mm 残るように
TAB_T = 1.3                    # 耳の厚さ（外側のステーに当たらない厚さ）
TAB_Y = (42.3, 45.6)           # 耳の前後の範囲（隣のサーボ2 のねじの頭にかからない）
TAB_TOP = 62.9                 # 耳の上の端（z）
HOLE_D = 2.2                   # 耳の穴（連結部品の穴と同じ）
CAM_W, CAM_FIT, CAM_DEPTH = 8.5, 0.3, 2.0
FPC_W = 7.0
FPC_DEPTH = 1.0               # ケーブルの溝の深さ


def bottom_z(y):
    """下の面（カメラの面）の高さ。根元の側（y 小）が薄く、前（y 大）ほど下へ出る"""
    return SERVO_FACE_Z - T_MIN - (y - Y0) * math.tan(math.radians(TILT_DEG))


def build():
    t = math.tan(math.radians(TILT_DEG))
    zlow = bottom_z(Y1) - 1
    # 板: 本体の幅（耳のところは連結部品の外まで）
    def slab(x0, x1, y0, y1):
        return (cq.Workplane("XY").box(x1 - x0, y1 - y0, SERVO_FACE_Z - zlow, centered=False)
                .translate((x0, y0, zlow)))
    body = slab(BODY_X[0], BODY_X[1], Y0, Y1).union(slab(LINK_X[0], LINK_X[1], Y0, min(TAB_Y[1], Y1)))
    # 下の面を傾いた平面で切る（平面より下を捨てる）
    L = 200
    cutter = (cq.Workplane("XY").box(L, L, L).translate((0, 0, -L / 2))
              .rotate((0, 0, 0), (1, 0, 0), -TILT_DEG)
              .translate((0, Y0, SERVO_FACE_Z - T_MIN)))
    body = body.cut(cutter)
    # 耳（連結部品の外側の面に重なる）
    for xa, xb in [(LINK_X[0] - TAB_T, LINK_X[0]), (LINK_X[1], LINK_X[1] + TAB_T)]:
        zb = bottom_z(TAB_Y[1])
        tab = (cq.Workplane("XY").box(xb - xa, TAB_Y[1] - TAB_Y[0], TAB_TOP - zb, centered=False)
               .translate((xa, TAB_Y[0], zb)))
        tab = tab.cut(cutter)
        for hy, hz in LINK_HOLES:
            tab = tab.cut(cq.Workplane("YZ").circle(HOLE_D / 2).extrude(10).translate((xa - 5, hy, hz)))
        body = body.union(tab)
    # カメラの穴（傾いた面から CAM_DEPTH 掘る）と、ケーブルの切り欠き（サーボ1 の側）
    hole = CAM_W + CAM_FIT
    zc = bottom_z(CAM_Y)
    n = cq.Vector(0, -math.sin(math.radians(TILT_DEG)), -math.cos(math.radians(TILT_DEG)))  # カメラの向き
    def tilted_box(w, l, d, dy):
        b = cq.Workplane("XY").box(w, l, d + 5).translate((0, dy, (d - 5) / 2))   # 面から内へ d、外へ 5
        # 局所の -z がカメラの向き。x 軸まわりに -TILT 回す
        return b.rotate((0, 0, 0), (1, 0, 0), -TILT_DEG).translate((CAM_X, CAM_Y, zc))
    body = body.cut(tilted_box(hole, hole, CAM_DEPTH, 0))
    # ケーブルの溝: カメラの穴から根元の側の端まで、深さ FPC_DEPTH
    run = (CAM_Y - Y0) / math.cos(math.radians(TILT_DEG)) + 2
    body = body.cut(tilted_box(FPC_W, run, FPC_DEPTH, -run / 2))
    return body, n


def camera_model():
    """カメラ（基板 8.5 角 × 1mm + レンズ Φ6.5 × 4mm）の目安の形。全体の STEP に入れる用"""
    zc = bottom_z(CAM_Y)
    cam = (cq.Workplane("XY").box(CAM_W, CAM_W, 1.0).translate((0, 0, CAM_DEPTH - 0.5))
           .union(cq.Workplane("XY").circle(3.25).extrude(-4.0).translate((0, 0, CAM_DEPTH - 1.0))))
    return cam.rotate((0, 0, 0), (1, 0, 0), -TILT_DEG).translate((CAM_X, CAM_Y, zc))


if __name__ == "__main__":
    import trimesh, numpy as np
    m, n = build()
    s = m.val()
    print("正しい立体", s.isValid(), "体積", round(s.Volume(), 1), "面", len(s.Faces()))
    cq.exporters.export(m, "camera_mount_screw.step")
    cq.exporters.export(camera_model(), "camera_model.step")
    # 印刷の向き: カメラの面を台へ（x 軸まわりに +TILT 回すと、カメラの面が下を向いて水平になる）
    cq.exporters.export(m, "/tmp/_cm.stl", tolerance=0.01, angularTolerance=0.1)
    tm = trimesh.load("/tmp/_cm.stl")
    tm.apply_transform(trimesh.transformations.rotation_matrix(math.radians(TILT_DEG), [1, 0, 0]))
    tm.apply_translation(-tm.bounds[0])
    tm.export("camera_mount_screw.stl")
    print("camera_mount_screw.stl 閉じた形", tm.is_volume, "大きさ", np.round(tm.extents, 1).tolist(),
          "重さ(PLA) 約", round(tm.volume * 1.24e-3, 1), "g")
