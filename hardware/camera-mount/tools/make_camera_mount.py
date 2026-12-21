"""
カメラ（XIAO ESP32S3 Sense のカメラを延長したもの）を、サーボ2（RS204MD）の本体に止める台を作る
（hardware/camera-mount で実行）
    pip install trimesh manifold3d numpy
    python tools/make_camera_mount.py

付ける面
  サーボ2 の本体のうち、腕をまっすぐ前に伸ばしたときに下を向く面（腕を上げると前を向く面）。
  この面は 28 × 24mm で、四隅の近くにケースのねじの頭がある。台はねじの頭の間（腕の向きに 20mm）に
  両面テープで貼る。

形
  - 下の板（両面テープを貼る面。平ら）
  - カメラ（8.5 × 8.5mm の基板）を入れる四角い穴。カメラは穴の底に当たり、レンズは外を向く
  - ケーブル（FPC）を出す切り欠き（サーボ1 の側＝腕の根元の側に出す）
  印刷の向き: 下の板を台に置く（サポートなし）

寸法は要確認。カメラがゆるい・きついときは CAM_W / CAM_FIT を変える。
"""
import trimesh
from trimesh.creation import box

PLATE_L = 20.0      # 腕の向きの長さ（ねじの頭の間 約 21mm に入る）
PLATE_W = 20.0      # 横の幅（サーボの面は 23.7mm）
PLATE_T = 1.6       # 下の板の厚さ
CAM_W = 8.5         # カメラの基板の大きさ（正方形）
CAM_FIT = 0.3       # すき間（基板 + 0.3mm の穴）
CAM_DEPTH = 2.0     # カメラを入れる深さ（基板の厚さくらい）
WALL = 1.6          # カメラのまわりの壁の厚さ
FPC_W = 7.0         # ケーブルの切り欠きの幅


def build():
    plate = box(extents=[PLATE_W, PLATE_L, PLATE_T])
    plate.apply_translation([0, 0, PLATE_T / 2])
    hole = CAM_W + CAM_FIT
    outer = hole + 2 * WALL
    frame = box(extents=[outer, outer, CAM_DEPTH])
    frame.apply_translation([0, 0, PLATE_T + CAM_DEPTH / 2])
    m = trimesh.boolean.union([plate, frame], engine="manifold")
    pocket = box(extents=[hole, hole, CAM_DEPTH + 0.01])
    pocket.apply_translation([0, 0, PLATE_T + CAM_DEPTH / 2 + 0.005])
    # ケーブルの切り欠き（-y 側 = 腕の根元の側）
    slot = box(extents=[FPC_W, WALL + 1.0, CAM_DEPTH + 0.01])
    slot.apply_translation([0, -(hole / 2 + WALL / 2), PLATE_T + CAM_DEPTH / 2 + 0.005])
    m = trimesh.boolean.difference([m, pocket, slot], engine="manifold")
    return m


def main():
    m = build()
    m.export("camera_mount.stl")
    ok = trimesh.load("camera_mount.stl").is_volume
    print("camera_mount.stl: 閉じた形", ok, "大きさ", (m.bounds[1] - m.bounds[0]).round(1).tolist())
    assert ok


if __name__ == "__main__":
    main()
