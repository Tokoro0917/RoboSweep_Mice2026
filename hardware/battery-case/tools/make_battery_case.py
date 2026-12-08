"""
リポバッテリー（Kypom K6 11.1V 850mAh、KT850/35-3S、55 × 30 × 25mm）を入れるケースを作る
（hardware/battery-case で実行）
    pip install trimesh manifold3d numpy
    python tools/make_battery_case.py

上基板（全体 v11 の STEP「上基盤改 v3」）の後ろ寄りにある M3 の穴 4 つで止める。
  穴の位置（機体の座標、前が +y、右が +x）: x = -42.62 / 35.58、y = -46.43 / -55.75
ケースは片側（右）が開いた箱で、バッテリーを横から差し込む。開いた側には、抜けにくくする小さな段を付ける。
上の面は全部ふさがず、前後の長い辺に縁（TOP_LEDGE）を残して真ん中を開ける（軽くなり、バッテリーも見える）。
左右の耳の間（上基板のケーブルを通す大きな穴があるところ）には、何も置かない。

できるもの
  battery_case.stl      : 印刷用（床を下にする。サポートなし）
  battery_case_pose.stl : 機体の座標に置いたもの（確認用）
"""
import numpy as np
import trimesh
from trimesh.creation import box, cylinder

BOARD_TOP = 49.22                 # 上基板の上面（機体の座標 z）
BAT = (55.0, 30.0, 25.0)          # バッテリー（長さ x、幅 y、厚さ z）
GAP = 0.6                         # すき間（片側）
WALL = 2.0
FLOOR = 2.0
HOLES = [(-42.62, -46.43), (-42.62, -55.75), (35.58, -46.43), (35.58, -55.75)]   # M3
HOLE_D = 3.4
EAR_T = 4.0                       # ねじで止める耳の厚さ
CENTER_X = (-42.62 + 35.58) / 2   # 左右の穴の真ん中
BOARD_REAR = -60.75               # 上基板の後ろの端
BOX_REAR_Y = -38.2                # 箱の後ろの面（機体の座標 y）。アームの台（ステー、y = -0.8 から前）の 3mm 手前まで前に出した
                                  # 箱と耳の間は床の板でつなぐ
CABLE_HOLES = [(-3.89, -45.47, 14.0), (19.90, -47.75, 15.0)]   # 上基板の大きな穴の上（x, y, 直径）
LIP = 1.5                         # 開いた側の、抜けにくくする段の高さ
SCREW_L, SCREW_R = -42.62, 35.58  # 上基板を止める柱のねじ（y = -37.1）の x
SCREW_CLEAR = 3.3                 # そのねじの頭をよける距離
LINK_W = 1.6                      # つなぎの板が箱の下に入る幅
RAIL_H = 14.0                     # 耳と箱をつなぐ縦の壁（リブ）の高さ
TOP_LEDGE = 4.0                   # 上の面に残す縁の幅（バッテリーが上へ抜けないように）。ほかは開ける


def build():
    inner = np.array([BAT[0] + 2 * GAP, BAT[1] + 2 * GAP, BAT[2] + 2 * GAP])
    outer = inner + np.array([2 * WALL, 2 * WALL, FLOOR + WALL])
    y0 = BOX_REAR_Y
    cy = y0 + outer[1] / 2
    cx = CENTER_X
    z0 = BOARD_TOP
    shell = box(extents=outer)
    shell.apply_translation([cx, cy, z0 + outer[2] / 2])
    cav = box(extents=[inner[0] + WALL + 1, inner[1], inner[2]])      # 右（+x）側を開ける
    cav.apply_translation([cx + (WALL + 1) / 2, cy, z0 + FLOOR + inner[2] / 2])
    parts = [shell]
    # 耳（左右の穴まで）
    ear_y0, ear_y1 = -59.75, -42.43
    ear_y1 = max(ear_y1, min(y0 + outer[1], ear_y1))
    for hx in (-42.62, 35.58):
        x0 = hx - 4.0 if hx < cx else cx + outer[0] / 2 - LINK_W
        x1 = cx - outer[0] / 2 + LINK_W if hx < cx else hx + 4.0
        # 箱が前に出たときも、耳は穴のまわりだけ（板を止める柱のねじ y=-37.1 に当たらないように）
        ear = box(extents=[x1 - x0, ear_y1 - ear_y0, EAR_T])
        ear.apply_translation([(x0 + x1) / 2, (ear_y0 + ear_y1) / 2, z0 + EAR_T / 2])
        parts.append(ear)
    # 耳と箱を、左右の細い板でつなぐ。
    # 左右の耳の間（ケーブルの穴があるところ）には何も置かない。上基板を止める柱のねじ（y = -37.1）もよける
    if y0 > ear_y1:
        for sx0, sx1 in ((SCREW_L + SCREW_CLEAR, cx - outer[0] / 2 + LINK_W),
                         (cx + outer[0] / 2 - LINK_W, SCREW_R - SCREW_CLEAR)):
            link = box(extents=[sx1 - sx0, y0 - ear_y1 + 1.0, EAR_T])
            link.apply_translation([(sx0 + sx1) / 2, (ear_y1 - 0.5 + y0 + 0.5) / 2, z0 + EAR_T / 2])
            parts.append(link)
    # 補強: 箱の左右の壁を、耳の後ろの端まで縦の壁（リブ）として伸ばす（耳の上に立てる。赤い範囲の外）
    for xr in (cx - outer[0] / 2 + WALL / 2, cx + outer[0] / 2 - WALL / 2):
        rail = box(extents=[WALL, y0 - ear_y0 + WALL, RAIL_H])
        rail.apply_translation([xr, (ear_y0 + y0 + WALL) / 2, z0 + RAIL_H / 2])
        parts.append(rail)
    m = trimesh.boolean.union(parts, engine="manifold")
    cuts = [cav]
    for hx, hy in HOLES:
        c = cylinder(radius=HOLE_D / 2, height=20, sections=32)
        c.apply_translation([hx, hy, z0])
        cuts.append(c)
    # 上の面は全部ふさがない。前後の長い辺と、閉じた側の端に縁を残して、真ん中を開ける
    top = box(extents=[inner[0] - TOP_LEDGE + WALL + 1, inner[1] - 2 * TOP_LEDGE, WALL * 3])
    top.apply_translation([cx + TOP_LEDGE / 2 + (WALL + 1) / 2, cy, z0 + outer[2]])
    cuts.append(top)
    m = trimesh.boolean.difference([m] + cuts, engine="manifold")
    # 開いた側の床に、抜けにくくする段
    lip = box(extents=[WALL, inner[1] - 4, LIP])
    lip.apply_translation([cx + outer[0] / 2 - WALL / 2, cy, z0 + FLOOR + LIP / 2])
    m = trimesh.boolean.union([m, lip], engine="manifold")
    return m


def main(rear=None):
    global BOX_REAR_Y
    if rear is not None:
        BOX_REAR_Y = rear
    m = build()
    m.export("battery_case_pose.stl")
    p = m.copy()
    p.apply_translation(-p.bounds[0])
    p.export("battery_case.stl")
    ok = trimesh.load("battery_case.stl").is_volume
    print("battery_case.stl: 閉じた形", ok, "大きさ", (p.bounds[1] - p.bounds[0]).round(1).tolist(),
          "体積 %.1fcm3（PLA で約 %.0fg）" % (p.volume / 1000, p.volume / 1000 * 1.24))
    print("機体の座標での範囲", m.bounds.round(1).tolist())
    assert ok


if __name__ == "__main__":
    main()
