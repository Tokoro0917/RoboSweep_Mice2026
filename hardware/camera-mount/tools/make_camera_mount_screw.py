"""
ねじで止めるカメラの台（下向き 10°）と、カメラを押さえるふたを作る（hardware/camera-mount で実行）
    pip install cadquery numpy trimesh
    python tools/make_camera_mount_screw.py

カメラ
  XIAO ESP32S3 Sense のカメラ（OV2640、Union Image ZY-XSF3M2640B。Seeed の資料の外形図）
    - 四角い台: 8.5 × 8.5mm（±0.2）。裏の板（FPC + 鋼板）0.35mm を含めて高さ 2.65mm
    - 裏に硬いスポンジ 8 × 8 × 0.5mm（貼ってある）
    - 筒 Φ7.2: 四角い台から 2.0mm（裏から 4.65mm）。レンズ Φ5.4: 筒から 0.9mm（裏から 5.54mm）
    - ケーブル: 四角い台の 1 辺から、幅 6mm・厚さ 0.15mm で出る（裏の面の高さ）
  OV3660 など別のカメラに替わったときは、外形を測って下の CAM_* を直す。

付け方
  1. カメラを、レンズを外に向けて台の四角い穴に入れる。ケーブルは溝に入れ、腕の根元の側の端から出す。
  2. ふたをかぶせ（レンズの筒がふたの丸い穴から出る）、M3 のねじ（長さ 4mm）2 本を、台の穴（Φ3.0）に無理やりねじ込んで止める。
     ふたがカメラの四角い台の肩を押さえ、裏のスポンジが少しつぶれて、カメラががたつかない。
     裏にスポンジがないカメラは、厚さ 0.5mm くらいの両面テープかスポンジを裏に貼る。
  3. 台の平らな面をサーボ1（根元のサーボ）の下の面（腕を前に伸ばしたとき下を向く面）に当て、
     両側の耳を「サーボ連結部品」の外側に重ねる。耳の穴は、連結部品の下の列の、サーボ1 の前の側の穴
     （サーボ2 に近いほう）と同じ位置。そこのねじを、耳の厚さ（1.3mm）だけ長いものに替えて、連結部品と一緒に止める。
     台の上の面がサーボ1 の下の面に当たるので、2 本でも回らない（気になるときは、上の面に両面テープも貼る）。

  サーボ2 の下に付けないのは、ボールをつかむ姿勢で、吸着ユニットの金具の板がサーボ2 の下 4〜6mm まで来るから。
  サーボ1 の下は、腕をどう動かしても 10mm 以上あく。

形
  - カメラの中心は、左右ではサーボの本体（連結部品 2 枚の間）の真ん中 = 機体の中心線の上
  - 上の面（サーボと連結部品に当たる面）は平ら
  - 下の面はカメラの面で、腕を前に伸ばしたとき、腕の根元の側へ 10° 傾いている
    （見回す姿勢で、カメラが 10° 下を向く。1 区画先のボールが画像に収まる）
  印刷の向き
    台: カメラの面（下の面）を台に置く。耳は上を向く（サポートなし）
    ふた: 平らな板。どちらの面を下にしてもよい

座標は機体全体の STEP（hardware/cad/Mice_Sweep_full.step）と同じ（腕を前に伸ばした姿勢）。
"""
import math
import cadquery as cq

# ---- サーボ1 と連結部品（全体の STEP から） ----
SERVO_FACE_Z = 59.3            # サーボ1 の下の面
LINK_X = (-16.27, 8.73)        # 連結部品の外側の面（-x 側, +x 側）
LINK_HOLES = [(44.15, 60.6)]   # 連結部品の下の列の、サーボ1 の前の側の穴 (y, z)
BODY_X = (-13.27, 5.73)        # 連結部品の内側の面（この間にサーボの本体）

# ---- カメラ（Seeed の資料の外形図。単位 mm） ----
CAM_W = 8.5                    # 四角い台の幅（±0.2）
CAM_SQ_H = 2.65                # 裏の面から四角い台の肩まで（FPC + 鋼板 0.35 を含む）
CAM_FOAM = 0.5                 # 裏のスポンジ
CAM_BARREL_D, CAM_BARREL_H = 7.2, 4.65   # 筒の径、裏の面から筒の先まで
CAM_LENS_D, CAM_LENS_H = 5.4, 5.54       # レンズの径、裏の面から先まで
FPC_W = 6.0                    # ケーブルの幅

# ---- 台 ----
TILT_DEG = 10.0                # カメラを下に向ける角度
CAM_X = (BODY_X[0] + BODY_X[1]) / 2      # = -3.77。サーボの本体の真ん中（機体の中心線）
CAM_Y = 37.9                   # サーボ1 の下の面の前後の真ん中あたり
Y0, Y1 = 31.4, 45.6            # 台の前後の範囲（y）。前の端はサーボ1 の前の端
T_MIN = 3.5                    # 薄い側（根元の側の端）の板の厚さ。カメラの穴の底が 0.8mm 以上残るように
TAB_T = 1.3                    # 耳の厚さ（外側のステーに当たらない厚さ）
TAB_Y = (42.3, 45.6)           # 耳の前後の範囲（隣のサーボ2 のねじの頭にかからない）
TAB_TOP = 62.9                 # 耳の上の端（z）
HOLE_D = 2.2                   # 耳の穴（連結部品の穴と同じ）
POCKET_W = CAM_W + 0.4         # カメラの穴（外形の ±0.2 が入る）
POCKET_D = 3.0                 # カメラの穴の深さ。スポンジ込みの高さ 3.15 より 0.15 浅く、ふたで押さえる
FPC_SLOT_W = 7.0               # ケーブルの溝の幅
FPC_SLOT_END_D = 1.8           # ケーブルの溝の、根元の側の端での深さ（穴の縁では POCKET_D）

# ---- ふた ----
LID_T = 1.2                    # ふたの厚さ
LID_HOLE_D = CAM_BARREL_D + 0.4          # 筒を通す穴
SCREW_DX = 7.5                 # ねじの位置（カメラの中心から左右へ）
SCREW_PILOT_D, SCREW_PILOT_DEPTH = 3.0, 3.8   # 台の穴。M3 のねじを無理やりねじ込むとちょうどよく止まる（実機で確認）
SCREW_CLEAR_D = 3.4            # ふたの穴（M3 が通る）
SCREW_HEAD_D, SCREW_HEAD_H = 5.6, 2.1    # M3 なべ頭（当たりの確認用）
LID_FRONT = 1.2                # ふたの前の端: カメラの穴の前の縁からこれだけ前まで
FRONT_CHAMFER = 2.0            # 台の前の下の角を落とす量。つかむ姿勢で吸着ユニットの上の部品がいちばん近づく所

T = math.tan(math.radians(TILT_DEG))


def bottom_z(y):
    """下の面（カメラの面）の高さ。根元の側（y 小）が薄く、前（y 大）ほど下へ出る"""
    return SERVO_FACE_Z - T_MIN - (y - Y0) * T


def on_face(w):
    """カメラの面の座標（原点 = カメラの中心、-z = カメラの向き）で作った形を、機体の座標へ移す"""
    return w.rotate((0, 0, 0), (1, 0, 0), -TILT_DEG).translate((CAM_X, CAM_Y, bottom_z(CAM_Y)))


def face_box(w, l, z0, z1, dx=0.0, dy=0.0):
    """カメラの面の座標で、z0〜z1（+ が台の中）の箱"""
    return on_face(cq.Workplane("XY").box(w, l, z1 - z0).translate((dx, dy, (z0 + z1) / 2)))


def face_cyl(d, z0, z1, dx=0.0, dy=0.0):
    return on_face(cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((dx, dy, z0)))


def build():
    zlow = bottom_z(Y1) - 1
    def slab(x0, x1, y0, y1):
        return (cq.Workplane("XY").box(x1 - x0, y1 - y0, SERVO_FACE_Z - zlow, centered=False)
                .translate((x0, y0, zlow)))
    body = slab(LINK_X[0], LINK_X[1], Y0, Y1)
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
    # 前の下の角を落とす（つかむ姿勢で、吸着ユニットの上の部品がここに近づく）
    c = FRONT_CHAMFER
    wedge = (cq.Workplane("YZ").polyline([(Y1 - c - 5, bottom_z(Y1) - 5), (Y1 + 5, bottom_z(Y1) - 5),
                                         (Y1 + 5, bottom_z(Y1) + c + 5)]).close()
             .extrude(LINK_X[1] - LINK_X[0] + 2 * TAB_T + 2).translate((LINK_X[0] - TAB_T - 1, 0, 0)))
    body = body.cut(wedge)
    # カメラの穴
    body = body.cut(face_box(POCKET_W, POCKET_W, -1, POCKET_D))
    # ケーブルの溝: カメラの穴から根元の側の端まで（ふたの下を通る）。
    # 穴の縁ではケーブルの出る高さ（カメラの裏の面）まで深く、根元の側の端へ向かって浅くする（溝の底を残す）
    yb = (Y0 - CAM_Y) / math.cos(math.radians(TILT_DEG)) - 1
    slot = (cq.Workplane("YZ").polyline([(-POCKET_W / 2 + 0.5, -1), (-POCKET_W / 2 + 0.5, POCKET_D),
                                         (-POCKET_W / 2, POCKET_D), (yb, FPC_SLOT_END_D), (yb, -1)]).close()
            .extrude(FPC_SLOT_W).translate((-FPC_SLOT_W / 2, 0, 0)))
    body = body.cut(on_face(slot))
    # ふたのねじの下穴
    for sx in (-SCREW_DX, SCREW_DX):
        body = body.cut(face_cyl(SCREW_PILOT_D, -1, SCREW_PILOT_DEPTH, dx=sx))
    return body


def lid_local():
    """ふた（カメラの面の座標。台に当たる面が z = 0、外が -z）"""
    yb = (Y0 - CAM_Y) / math.cos(math.radians(TILT_DEG))     # 根元の側の端
    yf = POCKET_W / 2 + LID_FRONT                             # 前の端
    ly, dy = yf - yb, (yf + yb) / 2
    w = LINK_X[1] - LINK_X[0]
    dx = (LINK_X[0] + LINK_X[1]) / 2 - CAM_X
    lid = cq.Workplane("XY").box(w, ly, LID_T).translate((dx, dy, -LID_T / 2)).edges("|Z").fillet(1.0)
    lid = lid.cut(cq.Workplane("XY").circle(LID_HOLE_D / 2).extrude(LID_T + 2).translate((0, 0, -LID_T - 1)))
    for sx in (-SCREW_DX, SCREW_DX):
        lid = lid.cut(cq.Workplane("XY").circle(SCREW_CLEAR_D / 2).extrude(LID_T + 2)
                      .translate((sx, 0, -LID_T - 1)))
    return lid


def camera_local():
    """カメラ（外形図どおり）とふたのねじの頭（当たりの確認用）。カメラの面の座標"""
    # 裏の面の位置。スポンジ（0.5）が 0.15 つぶれて、四角い台の肩がふた（z = 0）に当たる
    zb = CAM_SQ_H
    sq = cq.Workplane("XY").box(CAM_W, CAM_W, CAM_SQ_H).translate((0, 0, zb - CAM_SQ_H / 2))
    barrel = cq.Workplane("XY").circle(CAM_BARREL_D / 2).extrude(CAM_BARREL_H - CAM_SQ_H).translate((0, 0, zb - CAM_BARREL_H))
    lens = cq.Workplane("XY").circle(CAM_LENS_D / 2).extrude(CAM_LENS_H - CAM_BARREL_H).translate((0, 0, zb - CAM_LENS_H))
    cam = sq.union(barrel).union(lens)
    for sx in (-SCREW_DX, SCREW_DX):
        cam = cam.union(cq.Workplane("XY").circle(SCREW_HEAD_D / 2).extrude(SCREW_HEAD_H)
                        .translate((sx, 0, -LID_T - SCREW_HEAD_H)))
    return cam, zb - CAM_LENS_H


def lens_tip():
    """レンズの先の位置（機体の座標）とカメラの向き"""
    _, zt = camera_local()
    a = math.radians(TILT_DEG)
    # カメラの面の座標 (0, 0, zt) を移す: x 軸まわりに -TILT 回して平行移動
    y = CAM_Y + (zt * math.sin(a))
    z = bottom_z(CAM_Y) + zt * math.cos(a)
    return (CAM_X, y, z), (0.0, -math.sin(a), -math.cos(a))


if __name__ == "__main__":
    import trimesh, numpy as np
    m = build()
    lid = on_face(lid_local())
    cam, _ = camera_local()
    cam = on_face(cam)
    for name, w in [("台", m), ("ふた", lid)]:
        s = w.val()
        print(name, "正しい立体", s.isValid(), "体積", round(s.Volume(), 1), "面", len(s.Faces()))
    cq.exporters.export(m, "camera_mount_screw.step")
    cq.exporters.export(lid, "camera_mount_lid.step")
    cq.exporters.export(cam, "camera_model.step")
    tip, n = lens_tip()
    print("レンズの先", np.round(tip, 2), "向き", np.round(n, 3))

    def to_stl(w, path, rot_deg):
        cq.exporters.export(w, "/tmp/_cm.stl", tolerance=0.01, angularTolerance=0.1)
        tm = trimesh.load("/tmp/_cm.stl")
        tm.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_deg), [1, 0, 0]))
        tm.apply_translation(-tm.bounds[0])
        tm.export(path)
        print(path, "閉じた形", tm.is_volume, "大きさ", np.round(tm.extents, 1).tolist(),
              "重さ(PLA) 約", round(tm.volume * 1.24e-3, 2), "g")
    # 印刷の向き: カメラの面を台へ（x 軸まわりに +TILT 回すと、カメラの面が下を向いて水平になる）
    to_stl(m, "camera_mount_screw.stl", TILT_DEG)
    to_stl(lid, "camera_mount_lid.stl", TILT_DEG)
