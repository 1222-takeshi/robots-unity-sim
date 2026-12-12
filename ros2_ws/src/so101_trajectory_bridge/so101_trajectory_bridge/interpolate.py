"""軌道の補間だけを行う小さいモジュール。ROS には触れない。

bridge_node が FollowJointTrajectory の軌道を /joint_commands へ流すとき、
時刻ごとの目標位置をここで線形補間する。ROS のパッケージを読み込まない
ので、素の pytest 環境でも単体テストができる。
"""


def interpolate(points, names, t):
    """時刻 t [s] における各関節の目標位置を線形補間で返す。

    points: [(time_from_start_s, {joint: pos}), ...]（時刻の昇順）。
    """
    if t <= points[0][0]:
        return dict(points[0][1])
    if t >= points[-1][0]:
        return dict(points[-1][1])
    for (t0, p0), (t1, p1) in zip(points, points[1:]):
        if t0 <= t <= t1:
            if t1 - t0 < 1e-9:
                return dict(p1)
            a = (t - t0) / (t1 - t0)
            return {n: p0[n] + a * (p1[n] - p0[n]) for n in names}
    return dict(points[-1][1])
