#!/usr/bin/env python3
"""balance_bot.urdf の自動確認（Python 標準ライブラリのみ）。

確認するのは **URDF の文面まで**。Unity に取り込んだあとの値（要件 v1.2.1 4.4.1 の M1〜M4）は
Unity 側（PendulumModelCheck.cs、P1-3/P1-4）で確認する。

期待値は2系統で、両方と照合する。
  [xacro] 元の xacro のプロパティ・引数の既定値から計算した値（相対誤差 1e-9）
  [req]   要件定義書 v1.2.1 の数値（FR-12 は ±1%、寸法・μ・原点は 1e-6、FR-2 の IMU ノイズ σ は 1e-6）
要素が欠けている・余分にある場合も FAIL にする（visual/collision/inertial は各1個、
base_footprint は空、<limit> は無し、タグの個数、確認項目の件数）。

使い方:
  verify_urdf.py --xacro <balance_bot.urdf.xacro> --urdf <balance_bot.urdf> \
                 --meshes <Urdf/meshes_dir> --stl-src <cad/envelopes>
終了コード: すべて PASS なら 0、1つでも FAIL なら 1
"""
import argparse
import collections
import hashlib
import pathlib
import sys
import xml.etree.ElementTree as ET

XACRO_NS = "{http://www.ros.org/wiki/xacro}"
EXPECTED_CHECKS = 135          # 確認項目の件数（この件数チェック自身を含む）。項目を増減したら更新する
TIGHT = 1e-9                   # [xacro] との照合
REQ_PCT = 0.01                 # [req] FR-12 の ±1%
REQ_DIM = 1e-6                 # [req] 寸法・原点・μ

PI = 3.14159265359             # xacro の PI プロパティと同じ値（[req] の rpy=π/2 の照合用）
REQ = {                        # 要件定義書 v1.2.1（FR-12, FR-13, FR-2, 4.4.1 M1）
    "base_mass": 0.45, "wheel_mass": 0.02, "imu_mass": 0.01, "total_mass": 0.50,
    "base_I": (5.888e-4, 8.700e-4, 1.189e-3),          # Ixx, Iyy, Izz
    "wheel_I_axis": 1.225e-5, "wheel_I_other": 6.29e-6,
    "wheel_r": 0.035, "wheel_w": 0.01, "tread": 0.11,
    "base_box": (0.14, 0.11, 0.06), "imu_box": (0.04, 0.03, 0.01),
    "imu_xyz": (0.05, 0.0, 0.04), "footprint_z": 0.07, "mu": 1.0,
    "wheel_axis": (0.0, 1.0, 0.0), "effort_limit": 30.0,
    "gyro_sigma": 2e-4, "accel_sigma": 1.7e-2,        # FR-2、4.4.2（Importer は引き継がないので Unity 側で設定する値）
}

results = []


class Missing(Exception):
    pass


def close(a, e, rel):
    return abs(a - e) <= max(rel * abs(e), 1e-15)


def fmt(v):
    if isinstance(v, (list, tuple)):
        return "(" + ", ".join(fmt(x) for x in v) + ")"
    if isinstance(v, float):
        return f"{v:.6g}"
    return str(v)


def check(name, getter, expected, rel=None):
    """getter は値を返す関数。要素が欠けていて取れなければ FAIL。"""
    try:
        actual = getter() if callable(getter) else getter
    except (Missing, AttributeError, KeyError, TypeError, ValueError, IndexError) as e:
        results.append(False)
        print(f"FAIL  {name}: missing/invalid ({type(e).__name__}: {e}) expected={fmt(expected)}")
        return
    if rel is not None:
        a_list = list(actual) if isinstance(actual, (list, tuple)) else [actual]
        e_list = list(expected) if isinstance(expected, (list, tuple)) else [expected]
        ok = len(a_list) == len(e_list) and all(close(float(a), float(e), rel) for a, e in zip(a_list, e_list))
    else:
        ok = actual == expected
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}: actual={fmt(actual)} expected={fmt(expected)}")


def one(parent, path):
    els = parent.findall(path)
    if len(els) != 1:
        raise Missing(f"<{path}> x{len(els)}")
    return els[0]


def attr(el, name):
    v = el.get(name)
    if v is None:
        raise Missing(f"@{name}")
    return v


def vec(el, name):
    return [float(x) for x in attr(el, name).split()]


def origin6(parent):
    o = one(parent, "origin")
    return vec(o, "xyz") + vec(o, "rpy")


def child_tags(el):
    return dict(sorted(collections.Counter(c.tag for c in el).items()))


def load_xacro_props(path):
    root = ET.parse(path).getroot()
    args = {a.get("name"): a.get("default") for a in root.iter(XACRO_NS + "arg")}
    props = {}
    for p in root.iter(XACRO_NS + "property"):
        val = p.get("value")
        if val.startswith("$(arg ") and val.endswith(")"):
            val = args[val[6:-1].strip()]
        elif "xacro.arg('" in val:
            name = val.split("xacro.arg('", 1)[1].split("'", 1)[0]
            val = args[name]
        props[p.get("name")] = float(val)
    return props


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xacro", required=True)
    ap.add_argument("--urdf", required=True)
    ap.add_argument("--meshes", required=True)
    ap.add_argument("--stl-src", required=True)
    a = ap.parse_args()

    X = load_xacro_props(a.xacro)
    r, w, mw, sep = X["wheel_radius"], X["wheel_width"], X["wheel_mass"], X["wheel_separation"]
    mb, L, W, H = X["base_mass"], X["base_length"], X["base_width"], X["base_height"]
    mi, ix, iy, iz = X["imu_mass"], X["imu_size_x"], X["imu_size_y"], X["imu_size_z"]
    xpi, com_z, mu = X["PI"], X["base_com_z"], X["wheel_mu"]

    U = ET.parse(a.urdf).getroot()
    links = {l.get("name"): l for l in U.findall("link")}
    joints = {j.get("name"): j for j in U.findall("joint")}
    LINK = lambda n: links[n] if n in links else (_ for _ in ()).throw(Missing(f"link {n}"))
    JOINT = lambda n: joints[n] if n in joints else (_ for _ in ()).throw(Missing(f"joint {n}"))

    print("== 構成（タグの個数）")
    check("robot name", lambda: U.get("name"), "balance_bot")
    check("top-level tags", lambda: child_tags(U),
          {"gazebo": 6, "joint": 4, "link": 5, "ros2_control": 1})
    check("link names", lambda: sorted(links),
          sorted(["base_footprint", "base_link", "left_wheel_link", "right_wheel_link", "imu_link"]))
    check("joint names", lambda: sorted(joints),
          sorted(["base_footprint_joint", "left_wheel_joint", "right_wheel_joint", "imu_joint"]))
    check("base_footprint is empty (no child elements)", lambda: len(list(LINK("base_footprint"))), 0)
    check("<limit> elements in URDF", lambda: len(list(U.iter("limit"))), 0)
    check("<mesh> references in URDF (Importer のパス解決が不要)", lambda: len(list(U.iter("mesh"))), 0)
    # 共通規約: <mesh filename> は URDF のフォルダからの相対パスで、../ も package:// も使わない
    # （URDF Importer v0.5.2 は ../ を package:// に置き換える。UrdfAssetPathHandler.cs:96-99）。参照先が実在すること
    urdf_dir = pathlib.Path(a.urdf).resolve().parent
    mesh_fn = [m.get("filename") or "" for m in U.iter("mesh")]
    check("<mesh filename> without ../ or package:// (0 件なら PASS)",
          lambda: [f for f in mesh_fn if "../" in f or "..\\" in f or f.startswith("/") or "://" in f], [])
    check("<mesh filename> files exist (URDF のフォルダから)",
          lambda: [f for f in mesh_fn if "://" in f or not (urdf_dir / f).is_file()], [])

    body = {  # link: (mass[xacro], geom tag, geom attrs[xacro], visual/collision rpy[xacro], inertia[xacro])
        "base_link": (mb, "box", {"size": [L, W, H]}, [0, 0, 0],
                      [mb * (W * W + H * H) / 12, mb * (L * L + H * H) / 12, mb * (L * L + W * W) / 12]),
        "left_wheel_link": (mw, "cylinder", {"radius": [r], "length": [w]}, [xpi / 2, 0, 0],
                            [mw * (3 * r * r + w * w) / 12] * 2 + [mw * r * r / 2]),
        "right_wheel_link": (mw, "cylinder", {"radius": [r], "length": [w]}, [xpi / 2, 0, 0],
                             [mw * (3 * r * r + w * w) / 12] * 2 + [mw * r * r / 2]),
        "imu_link": (mi, "box", {"size": [ix, iy, iz]}, [0, 0, 0],
                     [mi * (iy * iy + iz * iz) / 12, mi * (ix * ix + iz * iz) / 12, mi * (ix * ix + iy * iy) / 12]),
    }
    inertial_origin = {"base_link": [0, 0, com_z, 0, 0, 0], "left_wheel_link": [0, 0, 0, xpi / 2, 0, 0],
                       "right_wheel_link": [0, 0, 0, xpi / 2, 0, 0], "imu_link": [0, 0, 0, 0, 0, 0]}

    print("== リンク（visual / collision / inertial は各1個、原点、形状、質量、慣性）")
    for n, (m, gtag, gattrs, vrpy, inertia) in body.items():
        check(f"{n} child tags", lambda n=n: child_tags(LINK(n)), {"collision": 1, "inertial": 1, "visual": 1})
        check(f"{n} visual child tags", lambda n=n: child_tags(one(LINK(n), "visual")),
              {"geometry": 1, "material": 1, "origin": 1})
        check(f"{n} collision child tags", lambda n=n: child_tags(one(LINK(n), "collision")),
              {"geometry": 1, "origin": 1})
        check(f"{n} inertial child tags", lambda n=n: child_tags(one(LINK(n), "inertial")),
              {"inertia": 1, "mass": 1, "origin": 1})
        for tag in ("visual", "collision"):
            check(f"{n} {tag} geometry", lambda n=n, tag=tag: child_tags(one(one(LINK(n), tag), "geometry")), {gtag: 1})
            for k, v in gattrs.items():
                check(f"{n} {tag} {gtag} {k} [xacro]",
                      lambda n=n, tag=tag, k=k: vec(one(LINK(n), f"{tag}/geometry/{gtag}"), k), v, TIGHT)
            check(f"{n} {tag} origin xyz+rpy [xacro]", lambda n=n, tag=tag: origin6(one(LINK(n), tag)), [0, 0, 0] + vrpy, TIGHT)
        check(f"{n} inertial origin xyz+rpy [xacro]", lambda n=n: origin6(one(LINK(n), "inertial")), inertial_origin[n], TIGHT)
        check(f"{n} mass [xacro]", lambda n=n: float(attr(one(LINK(n), "inertial/mass"), "value")), m, TIGHT)
        check(f"{n} inertia ixx,iyy,izz,ixy,ixz,iyz [xacro]",
              lambda n=n: [float(attr(one(LINK(n), "inertial/inertia"), k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")],
              inertia + [0, 0, 0], TIGHT)

    print("== 要件 v1.2.1 の数値との直接比較（FR-12 質量・慣性 ±1%、FR-13 寸法・μ、FR-2 imu）")
    M = lambda n: float(attr(one(LINK(n), "inertial/mass"), "value"))
    I = lambda n, k: float(attr(one(LINK(n), "inertial/inertia"), k))
    check("FR-12 base_link mass", lambda: M("base_link"), REQ["base_mass"], REQ_PCT)
    for s in ("left", "right"):
        check(f"FR-12 {s}_wheel_link mass", lambda s=s: M(f"{s}_wheel_link"), REQ["wheel_mass"], REQ_PCT)
    check("FR-12 imu_link mass", lambda: M("imu_link"), REQ["imu_mass"], REQ_PCT)
    check("FR-12 total mass (all links)", lambda: sum(M(n) for n in body), REQ["total_mass"], REQ_PCT)
    check("FR-12 base_link Ixx,Iyy,Izz", lambda: [I("base_link", k) for k in ("ixx", "iyy", "izz")], REQ["base_I"], REQ_PCT)
    for s in ("left", "right"):
        n = f"{s}_wheel_link"
        check(f"FR-12 {n} I_axis (izz, inertial rpy π/2 で Y 軸)", lambda n=n: I(n, "izz"), REQ["wheel_I_axis"], REQ_PCT)
        check(f"FR-12 {n} I_other (ixx, iyy)", lambda n=n: [I(n, "ixx"), I(n, "iyy")], [REQ["wheel_I_other"]] * 2, REQ_PCT)
        check(f"FR-12 {n} inertial rpy", lambda n=n: origin6(one(LINK(n), "inertial"))[3:], [PI / 2, 0, 0], REQ_DIM)
        for tag in ("visual", "collision"):
            check(f"FR-13 {n} {tag} r,width",
                  lambda n=n, tag=tag: [float(attr(one(LINK(n), f"{tag}/geometry/cylinder"), k)) for k in ("radius", "length")],
                  [REQ["wheel_r"], REQ["wheel_w"]], REQ_DIM)
    for tag in ("visual", "collision"):
        check(f"FR-13 base_link {tag} box", lambda tag=tag: vec(one(LINK("base_link"), f"{tag}/geometry/box"), "size"), REQ["base_box"], REQ_DIM)
        check(f"FR-13 imu_link {tag} box", lambda tag=tag: vec(one(LINK("imu_link"), f"{tag}/geometry/box"), "size"), REQ["imu_box"], REQ_DIM)
    check("FR-12 base_link inertial origin (CoM at center)", lambda: origin6(one(LINK("base_link"), "inertial")), [0] * 6, REQ_DIM)

    print("== ジョイント（子要素の種類、親子、原点、軸、dynamics）")
    jexp = {
        "base_footprint_joint": ("fixed", "base_footprint", "base_link", [0, 0, 2 * r, 0, 0, 0], None),
        "left_wheel_joint": ("continuous", "base_link", "left_wheel_link", [0, sep / 2, -r, 0, 0, 0], [0, 1, 0]),
        "right_wheel_joint": ("continuous", "base_link", "right_wheel_link", [0, -sep / 2, -r, 0, 0, 0], [0, 1, 0]),
        "imu_joint": ("fixed", "base_link", "imu_link", [L / 2 - 0.02, 0, H / 2 + 0.01, 0, 0, 0], None),
    }
    for jn, (typ, par, chi, org, axis) in jexp.items():
        tags = {"child": 1, "origin": 1, "parent": 1}
        if axis:
            tags.update({"axis": 1, "dynamics": 1})
        check(f"{jn} child tags (no <limit> etc.)", lambda jn=jn: child_tags(JOINT(jn)), dict(sorted(tags.items())))
        check(f"{jn} type", lambda jn=jn: JOINT(jn).get("type"), typ)
        check(f"{jn} parent->child",
              lambda jn=jn: (attr(one(JOINT(jn), "parent"), "link"), attr(one(JOINT(jn), "child"), "link")), (par, chi))
        check(f"{jn} origin xyz+rpy [xacro]", lambda jn=jn: origin6(JOINT(jn)), org, TIGHT)
        if axis:
            check(f"{jn} axis [xacro]", lambda jn=jn: vec(one(JOINT(jn), "axis"), "xyz"), axis, TIGHT)
            check(f"{jn} axis == +Y [req 4.1]", lambda jn=jn: vec(one(JOINT(jn), "axis"), "xyz"), REQ["wheel_axis"], REQ_DIM)
            check(f"{jn} damping,friction", lambda jn=jn: [float(attr(one(JOINT(jn), "dynamics"), k)) for k in ("damping", "friction")],
                  [0.01, 0.01], TIGHT)
    check("FR-13 base_footprint_joint z == 0.07", lambda: origin6(JOINT("base_footprint_joint")), [0, 0, REQ["footprint_z"], 0, 0, 0], REQ_DIM)
    check("FR-13 tread (left y - right y)", lambda: origin6(JOINT("left_wheel_joint"))[1] - origin6(JOINT("right_wheel_joint"))[1], REQ["tread"], REQ_DIM)
    check("FR-2 imu_joint origin", lambda: origin6(JOINT("imu_joint")), list(REQ["imu_xyz"]) + [0, 0, 0], REQ_DIM)

    print("== Gazebo / ros2_control（摩擦 μ、effort の上下限、タグの個数）")
    gz = collections.Counter(g.get("reference") for g in U.findall("gazebo"))
    check("<gazebo> by reference", lambda: dict(sorted((str(k), v) for k, v in gz.items())),
          {"None": 1, "base_link": 1, "imu_link": 2, "left_wheel_link": 1, "right_wheel_link": 1})

    def gz_val(link, tag):
        vals = [float(e.text) for g in U.findall("gazebo") if g.get("reference") == link for e in g.findall(tag)]
        if len(vals) != 1:
            raise Missing(f"<gazebo reference={link}>/<{tag}> x{len(vals)}")
        return vals[0]
    for s in ("left", "right"):
        n = f"{s}_wheel_link"
        check(f"{n} mu1,mu2 [xacro wheel_friction_mu default]", lambda n=n: [gz_val(n, "mu1"), gz_val(n, "mu2")], [mu, mu], TIGHT)
        check(f"FR-13 {n} mu1,mu2 == 1.0", lambda n=n: [gz_val(n, "mu1"), gz_val(n, "mu2")], [REQ["mu"]] * 2, REQ_DIM)
    rc = lambda: one(U, "ros2_control")
    check("<ros2_control> joints", lambda: sorted(attr(j, "name") for j in rc().findall("joint")), ["left_wheel_joint", "right_wheel_joint"])
    for jn in ("left_wheel_joint", "right_wheel_joint"):
        def lim(jn=jn):
            j = [x for x in rc().findall("joint") if x.get("name") == jn]
            ci = one(j[0], "command_interface")
            return [float(p.text) for p in ci.findall("param")]
        check(f"ros2_control {jn} effort min,max", lim, [-REQ["effort_limit"], REQ["effort_limit"]], REQ_DIM)

    print("== IMU ノイズ（FR-2: gyro σ=2e-4、accel σ=1.7e-2、mean 0、gaussian）")
    def imu_noise(kind):
        imus = [i for g in U.findall("gazebo") if g.get("reference") == "imu_link" for i in g.iter("imu")]
        if len(imus) != 1:
            raise Missing(f"<gazebo reference=imu_link>//<imu> x{len(imus)}")
        return [one(imus[0], f"{kind}/{ax}/noise") for ax in ("x", "y", "z")]
    check("FR-2 imu gyro stddev x,y,z", lambda: [float(one(n, "stddev").text) for n in imu_noise("angular_velocity")],
          [REQ["gyro_sigma"]] * 3, REQ_DIM)
    check("FR-2 imu accel stddev x,y,z", lambda: [float(one(n, "stddev").text) for n in imu_noise("linear_acceleration")],
          [REQ["accel_sigma"]] * 3, REQ_DIM)
    check("FR-2 imu noise mean (gyro x,y,z, accel x,y,z)",
          lambda: [float(one(n, "mean").text) for k in ("angular_velocity", "linear_acceleration") for n in imu_noise(k)], [0.0] * 6, REQ_DIM)
    check("FR-2 imu noise type", lambda: [n.get("type") for k in ("angular_velocity", "linear_acceleration") for n in imu_noise(k)],
          ["gaussian"] * 6)

    print("== STL（FR-14: 9個、元ファイルと sha256 一致）")
    src = sorted(pathlib.Path(a.stl_src).glob("*.stl"))
    dst = pathlib.Path(a.meshes)
    h = lambda p: hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else "<missing>"
    check("FR-14 source STL count", len(src), 9)
    check("Urdf/meshes STL names", sorted(p.name for p in dst.glob("*.stl")), sorted(p.name for p in src))
    for s in src:
        check(f"STL {s.name} sha256", h(dst / s.name), h(s))

    check("number of checks", len(results) + 1, EXPECTED_CHECKS)
    n_fail = results.count(False)
    print(f"== SUMMARY: {'PASS' if n_fail == 0 else 'FAIL'}  checks={len(results)} pass={results.count(True)} fail={n_fail}")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
