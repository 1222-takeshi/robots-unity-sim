"""1 ステップで「送る内容」と「評価に使う全関節の期待値」を分けて決める（ROS に依存しない）。

送る内容は、そのステップの positions に書かれた関節だけ（keep_order なら書かれた順）。
評価に使う期待値は、書かれていない関節に直前の目標を引き継いだ全 6 関節ぶん。
"""
from so101_joint_commander import joints


def plan_step(last_target, step, limits):
    """(expected, sent, names, positions) を返す。

    expected  : 受ける側が丸めた後の全関節の目標（評価用）
    sent      : steps.csv に残す全関節の値（書かれていない関節は引き継いだ目標）
    names, positions : JointState に詰める配列（書かれた関節だけ）
    """
    merged = dict(last_target)
    merged.update(step['positions'])
    known = {k: v for k, v in merged.items() if k in limits}
    expected, _ = joints.clamp_target(known, limits)   # 知らない名前は無視される
    published = dict(step['positions'])
    sent = dict(merged)
    if not step['raw']:
        published.update({k: expected[k] for k in published if k in expected})
        sent.update(expected)
    names, positions = joints.ordered(published, step['keep_order'])
    return expected, sent, names, positions
