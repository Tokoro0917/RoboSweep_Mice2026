"""
アームの姿勢と、姿勢から姿勢へ動く途中で、どこにも当たらないかを、機体全体の CAD で確かめる
（リポジトリのいちばん上で実行）
    pip install cadquery trimesh python-fcl numpy
    python hardware/arm/tools/check_arm_poses.py [--config software/firmware/robot-stm32/Core/Inc/{config,robot_auto}.h]

使うもの
  hardware/cad/Mice_Sweep_full.step（カメラの台とカメラが入った版）
  config.h と robot_auto.h / robot_remote.h の ARM_*_PHI / ARM_*_PSI（--config を付けたとき。付けなければ下の POSES）

角度（config.h と同じ。度）
  φ: 腕の角度。サーボ1 の軸 → サーボ2 の軸 の向きが、前の水平から上へ何度か
  ψ: 吸着ユニットの角度。腕に対する口の向き。0 = 腕に直角（腕を前に水平にしたとき口が真下）、+ は口が前・上へ
  STEP の姿勢は φ = 0、ψ = 25

確かめること
  - 腕（サーボ1・2 の本体、連結部品、カメラの台、カメラ）と、機体（台・基板・ステー・電池ケースなど）
  - 吸着ユニット（金具・ホーン・インペラ・モーター）と、機体・腕
  - ボールを持っている動き（つかむ → 構える → 持ったまま見る → 投げる）は、ボールも
  - つかみに行くとき、吸着ユニットが床のボールを横から押さないか
  - ホームの姿勢で、床から 55mm より下に、回る中心から 80mm より外へ出る物がないか（その場で回っても壁に当たらない）
"""
import argparse
import re
import sys

import numpy as np
import trimesh
from trimesh.collision import CollisionManager

STEP = "hardware/cad/Mice_Sweep_full.step"
FLOOR = -3.4
STEP_PSI = 25.0
TURN_CENTER = (-3.2, -7.75)          # 回る中心（車軸の真ん中）(x, y)
CATCH_BALL = (-3.15, 105.95, FLOOR + 35.0)   # つかむ姿勢（腕 30°・吸着ユニット -19°）でのボールの中心
BALL_R = 35.0

# config.h を読まないときの姿勢 [度]
POSES = {
    "CATCH_PRE": (70.0, -19.0), "CATCH": (30.0, -19.0), "HOME": (90.0, 90.0), "SCAN": (85.0, 100.0),
    "CARRY": (135.0, 50.0), "THROW_READY": (135.0, 50.0), "THROW_U": (135.0, 30.0), "THROW_END": (60.0, 30.0),
}


def read_config(paths):
    t = "\n".join(open(p, encoding="utf-8").read() for p in paths)
    v = {k: float(x) / 10.0 for k, x in re.findall(r"#define\s+ARM_(\w+?)\s+\(?(-?\d+)\)?", t)}
    return {
        "CATCH_PRE": (v["CATCH_PRE_PHI"], v["CATCH_PSI"]), "CATCH": (v["CATCH_PHI"], v["CATCH_PSI"]),
        "HOME": (v["HOME_PHI"], v["HOME_PSI"]), "SCAN": (v["SCAN_PHI"], v["SCAN_PSI"]),
        "CARRY": (v["CARRY_PHI"], v["CARRY_PSI"]),
        "THROW_READY": (v["THROW_READY_PHI"], v["THROW_READY_PSI"]),
        "THROW_U": (v["THROW_READY_PHI"], v["THROW_PSI"]), "THROW_END": (v["THROW_PHI"], v["THROW_PSI"]),
    }


def load_step(path):
    """STEP を読み、部品ごとに (名前のパス, 三角形の形) を返す"""
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.TDF import TDF_LabelSequence, TDF_Label
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location
    import cadquery as cq
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    r.ReadFile(path)
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(lab):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"
    out = []

    def walk(lab, path, loc):
        if st.IsAssembly_s(lab):
            seq = TDF_LabelSequence()
            st.GetComponents_s(lab, seq)
            for i in range(1, seq.Length() + 1):
                c = seq.Value(i)
                ref = TDF_Label()
                st.GetReferredShape_s(c, ref)
                walk(ref, path + [name(c)], loc.Multiplied(st.GetLocation_s(c)))
        else:
            shape = cq.Shape.cast(st.GetShape_s(lab).Moved(loc))
            v, f = shape.tessellate(0.1, 0.5)
            if f:
                out.append(("/".join(path), trimesh.Trimesh([(p.x, p.y, p.z) for p in v], f, process=False)))
    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), [name(roots.Value(i))], TopLoc_Location())
    return out


def group(n):
    """fixed（機体）/ arm（サーボ1 と一緒に回る）/ eff（サーボ2 と一緒に回る）"""
    horn = any(k in n for k in ("BS3354", "BS0168", "BS0532"))
    if "RS204MD (1):1/" in n:
        return "fixed" if horn else "arm"        # サーボ1 のホーンはステーに止まっている
    if "RS204MD (1):2/" in n:
        return "eff" if horn else "arm"          # サーボ2 のホーンは吸着ユニットの金具に止まっている
    if "サーボ連結部品" in n or "camera" in n:
        return "arm"
    if any(k in n for k in ("robosweep_effector", "robosweep_impeller", "robosweep_bracket", "motor_nfp")):
        return "eff"
    return "fixed"


def rx(deg, c):
    a = np.radians(deg)
    t = np.eye(4)
    t[1:3, 1:3] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    p = np.array([0.0, c[0], c[1]])
    t[:3, 3] = p - t[:3, :3] @ p
    return t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", nargs="+", help="config.h と、機体ごとの robot_auto.h か robot_remote.h")
    ap.add_argument("--step", default=STEP)
    a = ap.parse_args()
    poses = read_config(a.config) if a.config else POSES
    parts = load_step(a.step)
    horns = [m.bounds for n, m in parts if "BS3354" in n]
    centers = sorted(((b[0][1] + b[1][1]) / 2, (b[0][2] + b[1][2]) / 2) for b in horns)
    a1, a2 = centers[0], centers[1]                  # サーボ1・2 の軸 (y, z)
    print(f"サーボ1 の軸 {np.round(a1, 2)}, サーボ2 の軸 {np.round(a2, 2)}")

    # ボールを吸着ユニットの座標で持つ
    cat = poses["CATCH"]
    t_c = rx(cat[0], a1) @ rx(cat[1] - STEP_PSI, a2)
    ball = trimesh.creation.icosphere(subdivisions=3, radius=BALL_R)
    ball.apply_translation(np.linalg.inv(t_c)[:3, :3] @ np.array(CATCH_BALL) + np.linalg.inv(t_c)[:3, 3])

    mgr = {g: CollisionManager() for g in ("fixed", "arm", "eff", "ball")}
    meshes = {}
    for n, m in parts:
        g = group(n)
        key = n.split("/")[-1] if g == "fixed" else n
        meshes[key] = (g, m)
        mgr[g].add_object(key, m)
    meshes["ball"] = ("ball", ball)
    mgr["ball"].add_object("ball", ball)

    def place(phi, psi):
        ta = rx(phi, a1)
        te = ta @ rx(psi - STEP_PSI, a2)
        for k, (g, m) in meshes.items():
            if g == "arm":
                mgr["arm"].set_transform(k, ta)
            elif g in ("eff", "ball"):
                mgr[g].set_transform(k, te)
        return ta, te

    def hits(phi, psi, with_ball):
        place(phi, psi)
        res = set()
        pairs = [("arm", "fixed"), ("eff", "fixed"), ("eff", "arm")]
        if with_ball:
            pairs += [("ball", "fixed"), ("ball", "arm")]
        for x, y in pairs:
            _, names = mgr[x].in_collision_other(mgr[y], return_names=True)
            res |= {tuple(sorted((p, q))) for p, q in names}
        return res
    base = hits(0.0, STEP_PSI, False)   # STEP の姿勢で触れている所（ホーンとサーボなど、もともと付いている所）
    base = {p for p in base if not any("camera" in s for s in p)}

    def bad(phi, psi, with_ball=False):
        return sorted(hits(phi, psi, with_ball) - base)

    def pts(phi, psi, groups=("arm", "eff")):
        ta, te = place(phi, psi)
        out = []
        for k, (g, m) in meshes.items():
            if g in groups:
                t = ta if g == "arm" else te
                out.append(m.vertices @ t[:3, :3].T + t[:3, 3])
        return np.vstack(out)

    ok = True
    print("\n姿勢")
    for k, (phi, psi) in poses.items():
        wb = (k.startswith("THROW") and k != "THROW_END") or k in ("SCAN", "CARRY")   # 見回す姿勢は、ボールを持ったまま見ることもある
        b = bad(phi, psi, wb)
        zmin = pts(phi, psi)[:, 2].min()
        print(f"  {k:12s} φ={phi:6.1f} ψ={psi:6.1f}  {'当たらない' if not b else '当たる: ' + str(b[:3])}  いちばん低い所 {zmin:.1f}mm")
        ok &= not b
    v = pts(*poses["HOME"])
    low = v[v[:, 2] < 55.0]
    r = np.max(np.hypot(low[:, 0] - TURN_CENTER[0], low[:, 1] - TURN_CENTER[1])) if len(low) else 0.0
    print(f"  ホームで床から 55mm より下の物の、回る中心からのいちばん遠い所 {r:.1f}mm（80mm 以下なら壁に当たらない）")
    ok &= r <= 80.0

    def path(p0, p1, with_ball=False, n=41):
        for t in np.linspace(0, 1, n):
            f, s = p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t
            b = bad(f, s, with_ball)
            if b:
                return f"φ={f:.1f} ψ={s:.1f} で当たる: {b[:2]}"
        return None
    P = poses
    moves = [("ホーム → 構え（つかむ）", P["HOME"], P["CATCH_PRE"], False),
             ("構え → つかむ（腕を下ろす）", P["CATCH_PRE"], P["CATCH"], False),
             ("つかむ → 運ぶ（ボールあり）", P["CATCH"], P["CARRY"], True),
             ("つかむ → 構える（ボールあり）", P["CATCH"], P["THROW_READY"], True),
             ("運ぶ → 構える（ボールあり）", P["CARRY"], P["THROW_READY"], True),
             ("構える → 先端を振る（ボールあり）", P["THROW_READY"], P["THROW_U"], True),
             ("先端を振る → 根元を振る（ボールあり）", P["THROW_U"], P["THROW_END"], True),
             ("投げたあと → 見回す", P["THROW_END"], P["SCAN"], False),
             ("運ぶ → 持ったまま見る（ボールあり）", P["CARRY"], P["SCAN"], True),
             ("持ったまま見る → 運ぶ（ボールあり）", P["SCAN"], P["CARRY"], True)]
    for k in ("CATCH", "CATCH_PRE", "SCAN", "THROW_END", "THROW_READY", "CARRY"):   # ホーム: 腕を先に、次に吸着ユニット
        mid = (P["HOME"][0], P[k][1])
        moves.append((f"{k} → ホーム（腕）", P[k], mid, k == "CATCH"))
        moves.append((f"{k} → ホーム（吸着ユニット）", mid, P["HOME"], k == "CATCH"))
    print("\n動く途中")
    for label, p0, p1, wb in moves:
        r = path(p0, p1, wb)
        print(f"  {label:34s} {'当たらない' if r is None else r}")
        ok &= r is None

    # 投げるときは 2 つのサーボを同時に振る。どちらが速くても当たらないように、途中の角度の組み合わせを全部見る
    a0, a1_ = P["THROW_READY"], P["THROW_END"]
    ng = [(f, q) for f in np.linspace(a0[0], a1_[0], 14) for q in np.linspace(a0[1], a1_[1], 11) if bad(f, q, True)]
    print(f"  投げる途中の、角度の組み合わせ全部          {'当たらない' if not ng else '当たる: ' + str(ng[:3])}")
    ok &= not ng

    # つかみに行くとき、床のボールを横から押さないか
    bc = np.array(CATCH_BALL)
    worst = -1e9
    for t in np.linspace(0, 0.95, 39):
        f = P["CATCH_PRE"][0] + (P["CATCH"][0] - P["CATCH_PRE"][0]) * t
        s = P["CATCH_PRE"][1] + (P["CATCH"][1] - P["CATCH_PRE"][1]) * t
        d = np.linalg.norm(pts(f, s, ("eff",)) - bc, axis=1).min()
        worst = max(worst, BALL_R - d)
    print(f"\n腕を下ろす途中で、吸着ユニットがボールにいちばん近づく所: すき間 {-worst:.1f}mm（0 より大きければ押さない）")
    ok &= worst < 0
    print("\nすべて OK" if ok else "\nNG")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
