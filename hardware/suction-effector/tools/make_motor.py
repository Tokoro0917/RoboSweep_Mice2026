"""
吸引モーター NFP-D8620-3665（コアレス）の外形を STEP で作る（hardware/suction-effector で実行）
    pip install cadquery
    python tools/make_motor.py

寸法はメーカー（NFP Motor）の外形図から:
  本体 Φ8.6 ± 0.05、長さ 20 ± 0.2
  軸側の出っ張り（軸受けの部分） Φ2.4、高さ 0.3
  軸 Φ1.2、本体の端面からの長さ 5.1 ± 0.3（出っ張りを含む）
  リード線 2 本は反対側の端面から出る（線の位置の寸法は図にないので、形には入れない）
向き: 軸を下（-z）。本体の軸側の端面が z = 0、軸の先が z = -5.1（吸着ユニットに差し込んだ向きと同じ）。
"""
import cadquery as cq

BODY_D, BODY_L = 8.6, 20.0
BOSS_D, BOSS_H = 2.4, 0.3
SHAFT_D, SHAFT_L = 1.2, 5.1


def build():
    m = cq.Workplane().circle(BODY_D / 2).extrude(BODY_L)
    m = m.union(cq.Workplane().circle(BOSS_D / 2).extrude(-BOSS_H))
    m = m.union(cq.Workplane().circle(SHAFT_D / 2).extrude(-SHAFT_L))
    return m


if __name__ == "__main__":
    m = build()
    cq.exporters.export(m, "motor_nfp-d8620.step")
    cq.exporters.export(m, "motor_nfp-d8620.stl", tolerance=0.01, angularTolerance=0.05)
    s = m.val(); bb = s.BoundingBox()
    print("motor_nfp-d8620.step: 正しい立体", s.isValid(), "面", len(s.Faces()), f"大きさ {bb.xlen:.2f} × {bb.ylen:.2f} × {bb.zlen:.2f}")
