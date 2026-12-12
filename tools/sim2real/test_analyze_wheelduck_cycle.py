"""analyze_wheelduck_cycle の単体テスト（合成データ）。"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import analyze_wheelduck_cycle as awc  # noqa: E402


def test_unity_to_ros():
    # v_ros = (z_u, -x_u, y_u)
    assert awc.unity_to_ros((1.0, 2.0, 3.0)) == (3.0, -1.0, 2.0)


def test_parse_detail():
    detail = "tcp_dist=0.0257 obj_in_tcp=(-0.0030,0.0030,-0.0253)"
    assert awc.parse_detail_scalar(detail, "tcp_dist") == 0.0257
    assert awc.parse_detail_vec(detail, "obj_in_tcp") == (-0.0030, 0.0030, -0.0253)
    assert awc.parse_detail_vec(detail, "missing") is None


def _write_attempt(d: Path, suffix: str):
    events = [
        {"t": 10.0, "event": "attach",
         "detail": "tcp_dist=0.026 obj_in_tcp=(-0.0030,0.0030,-0.0253)"},
        # 解放時点の対象物中心（Unity 系）: ROS では (0.05, 0.0, 0.13)
        {"t": 20.0, "event": "release",
         "detail": "obj_in_tcp=(-0.0036,0.0024,-0.0260) obj_world=(0.0,0.13,0.05)"},
    ]
    with open(d / f"events{suffix}.jsonl", "w") as f:
        for e in events:
            f.write(json.dumps(e) + "\n")
    # 時系列: 解放後の静止位置は Unity 系で (0.0, 0.0756, 0.05)
    # → ROS 系 (0.05, 0.0, 0.0756)。落下量は 0.13 - 0.0756 = 0.0544 m。
    with open(d / f"timeseries{suffix}.csv", "w") as f:
        f.write("sim_time,tcp_x,tcp_y,tcp_z,obj_x,obj_y,obj_z,grip_pos,"
                "grip_target_deg,attached,tcp_qx,tcp_qy,tcp_qz,tcp_qw,"
                "obj_qx,obj_qy,obj_qz,obj_qw\n")
        for i in range(500):
            t = 20.0 + i * 0.005
            f.write(f"{t},0,0,0,0.0,0.0756,0.05,0,0,0,0,0,0,1,0,0,0,1\n")
    pick = {"legs": [
        {"leg": "ready", "mode": "z", "ik_pos_err_m": 0.02,
         "settled": True, "final_joint_err_rad": 0.004},
        {"leg": "lift", "mode": "full", "ik_pos_err_m": 0.006,
         "settled": False, "final_joint_err_rad": 0.037},
    ]}
    with open(d / f"pick_results{suffix}.json", "w") as f:
        json.dump(pick, f)


def test_analyze_directory(tmp_path):
    _write_attempt(tmp_path, "")
    _write_attempt(tmp_path, "_attempt3")
    result = awc.analyze_directory(tmp_path)
    final = result["attempts"]["final"]
    assert final["attach"]["tcp_dist_m"] == 0.026
    assert final["attach"]["within_existing_read_m"] is True
    rel = final["release"]
    assert abs(rel["obj_center_ros"][2] - 0.13) < 1e-9
    assert abs(rel["drop_m"] - (0.13 - 0.0756)) < 1e-9
    assert rel["final_within_tray_footprint"] is True
    pick = final["pick"]
    assert pick["interrupted_leg"] == "lift"
    assert pick["legs"][0]["ik_pos_err_m"] == 0.02
    assert "3" in result["attempts"]


def test_analyze_fix_results():
    data = {
        "at_release": {"obj": [0.0533, 0.0186, 0.0946], "attached": 1},
        "final": {"obj": [0.052, 0.0014, 0.0756], "attached": 0},
        "ik_pos_err_m": 0.0014,
        "place_fix": {"settled": True, "joint_err": 0.0036},
    }
    out = awc.analyze_fix_results(data)
    # 配置目標は (0.055, 0.0, 0.0826)
    err = out["place_reach_err_m"]
    assert abs(err[0] - (0.0533 - 0.055)) < 1e-9
    assert abs(err[1] - 0.0186) < 1e-9
    assert abs(err[2] - (0.0946 - 0.0826)) < 1e-9
    assert out["place_reach_err_norm_m"] > 0.018
