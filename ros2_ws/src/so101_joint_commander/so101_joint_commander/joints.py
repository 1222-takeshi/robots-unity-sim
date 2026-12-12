"""SO-101 の関節表と、目標角の検証・制限（ROS に依存しない部分）。

関節名と可動範囲は so101_new_calib.urdf（SO-ARM100 a758567）と同じ。
URDF のパスを渡せば、そこから読み直す（表と食い違えば URDF を使う）。
"""
import math
import xml.etree.ElementTree as ET

JOINT_NAMES = (
    'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper',
)

# [rad] (lower, upper)
DEFAULT_LIMITS = {
    'shoulder_pan': (-1.91986, 1.91986),
    'shoulder_lift': (-1.74533, 1.74533),
    'elbow_flex': (-1.69, 1.69),
    'wrist_flex': (-1.65806, 1.65806),
    'wrist_roll': (-2.74385, 2.84121),
    'gripper': (-0.174533, 1.74533),
}


class ClockStartWatch:
    """ノードの時計が一度も進まないまま、壁時計で timeout_s が過ぎたかを見る（ROS に依存しない）。

    use_sim_time:=true で /clock が来ないと、時計が止まったまま（タイマーも動かない）になる。
    一度でも進めば以後は見ない（シミュレーションの一時停止は異常にしない）。timeout_s <= 0 なら無効。
    """

    def __init__(self, timeout_s):
        self.timeout_s = float(timeout_s)
        self._first_clock = None
        self._first_wall = None
        self.started = False

    def update(self, clock_ns, wall_s):
        """時計の値（ns）と壁時計（s）を渡す。進まないまま timeout_s を過ぎたら True。"""
        if self.started or self.timeout_s <= 0:
            return False
        if self._first_clock is None:
            self._first_clock, self._first_wall = clock_ns, wall_s
            return False
        if clock_ns != self._first_clock:
            self.started = True
            return False
        return wall_s - self._first_wall >= self.timeout_s


def default_urdf_path():
    """so101_description の URDF のパス。入っていなければ空文字。"""
    try:
        import os
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('so101_description'), 'urdf', 'so101_new_calib.urdf')
    except Exception:  # so101_description が無い環境（単体テストなど）
        return ''


def resolve_limits(path):
    """可動範囲の表を返す: (limits, 警告のリスト)。

    path の URDF があれば、そこから読む（6 関節がそろっていなければ ValueError）。表と食い違えば警告つきで URDF を使う。
    URDF が無ければ組み込みの表を使い、その旨を警告に入れる。
    """
    import os
    warnings = []
    if path and os.path.exists(path):
        from_urdf = load_limits_from_urdf(path)
        for n in JOINT_NAMES:
            if n not in from_urdf:
                raise ValueError(f'{path}: joint {n} not found')
            if any(abs(a - b) > 1e-6 for a, b in zip(from_urdf[n], DEFAULT_LIMITS[n])):
                warnings.append(f'{n}: URDF limits {from_urdf[n]} differ from the built-in table; using URDF')
        return {n: from_urdf[n] for n in JOINT_NAMES}, warnings
    warnings.append('URDF not found; using the built-in joint limit table')
    return dict(DEFAULT_LIMITS), warnings


def load_limits_from_urdf(path):
    """URDF の revolute/prismatic 関節の limit を {name: (lower, upper)} で返す。"""
    root = ET.parse(path).getroot()
    limits = {}
    for joint in root.findall('joint'):
        if joint.get('type') not in ('revolute', 'prismatic'):
            continue
        lim = joint.find('limit')
        if lim is None:
            continue
        limits[joint.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))
    return limits


def clamp(name, value, limits=None):
    """(制限後の値, 制限したか) を返す。知らない関節名は KeyError。"""
    lo, hi = (limits or DEFAULT_LIMITS)[name]
    if value < lo:
        return lo, True
    if value > hi:
        return hi, True
    return value, False


def normalize_target(target, names=JOINT_NAMES, allow_unknown=False):
    """目標を {name: rad} にする。

    target は {name: value} か、names と同じ長さのリスト。
    空、知らない関節名（allow_unknown=False のとき）、NaN/Inf、長さの違いは ValueError。
    allow_unknown=True は、知らない名前を受ける側が無視することの確認用（名前の扱いの試験）。
    """
    if isinstance(target, dict):
        if not target:
            raise ValueError('positions is empty')
        out = {}
        for k, v in target.items():
            if k not in DEFAULT_LIMITS and not allow_unknown:
                raise ValueError(f'unknown joint: {k}')
            out[k] = float(v)
    else:
        values = list(target)
        if not values:
            raise ValueError('positions is empty')
        if len(values) != len(names):
            raise ValueError(f'expected {len(names)} positions, got {len(values)}')
        if len(set(names)) != len(names):
            raise ValueError('duplicate joint names')
        for n in names:
            if n not in DEFAULT_LIMITS and not allow_unknown:
                raise ValueError(f'unknown joint: {n}')
        out = {n: float(v) for n, v in zip(names, values)}
    for k, v in out.items():
        if not math.isfinite(v):
            raise ValueError(f'{k}: position must be finite, got {v}')
    return out


def clamp_target(target, limits=None):
    """{name: rad} を制限して、(制限後の dict, 制限した関節名のリスト) を返す。"""
    out, clamped = {}, []
    for k, v in target.items():
        if k not in (limits or DEFAULT_LIMITS):  # 知らない名前はそのまま通す（受ける側の無視を確かめるため）
            out[k] = v
            continue
        out[k], c = clamp(k, v, limits)
        if c:
            clamped.append(k)
    return out, clamped


def ordered(target, keep_order=False):
    """JointState に詰める順で (names, positions) を返す。

    既定は関節表の順（target にある関節だけ。知らない名前は最後に、与えられた順で）。
    keep_order=True なら target の順のまま（名前の並びを変えた指令の試験用）。
    """
    if keep_order:
        names = list(target)
    else:
        names = [n for n in JOINT_NAMES if n in target] + [n for n in target if n not in JOINT_NAMES]
    return names, [target[n] for n in names]


PROFILES = ('hold', 'step', 'pose', 'limits')


def load_sequence(data):
    """YAML を読み込んだ dict から、目標の列を返す。

    形式:
      criteria_profile: step      # hold / step / pose / limits（so101_eval が判定する項目を選ぶ。省略は step）
      hold_s: 3.0                 # 各ステップの既定の保持時間 [s]
      criteria: {coverage_max_gap_s: 0.2}   # so101_eval だけが読む（カバー率などの基準の上書き）。ここでは読まない
      steps:
        - name: home              # 任意
          positions: {shoulder_pan: 0.0, ...}   # または 6 要素のリスト（空は不可）
          hold_s: 3.0
          raw: false              # true なら送る側で可動範囲に制限しない（範囲外の試験用）
          raw_names: false        # true なら知らない関節名も送る（名前の扱いの試験用）
          keep_order: false       # true なら positions の並びのまま name に詰める
    """
    if not isinstance(data, dict) or 'steps' not in data:
        raise ValueError("sequence file needs a top-level 'steps' list")
    profile = str(data.get('criteria_profile', 'step'))
    if profile not in PROFILES:
        raise ValueError(f'criteria_profile must be one of {PROFILES}, got {profile!r}')
    default_hold = float(data.get('hold_s', 3.0))
    steps = []
    for i, s in enumerate(data['steps']):
        if 'positions' not in s:
            raise ValueError(f'step {i}: positions is required')
        hold = float(s.get('hold_s', default_hold))
        if not (math.isfinite(hold) and hold > 0):
            raise ValueError(f'step {i}: hold_s must be finite and > 0')
        raw_names = bool(s.get('raw_names', False))
        steps.append({
            'name': str(s.get('name', f'step{i}')),
            'positions': normalize_target(s['positions'], allow_unknown=raw_names),
            'hold_s': hold,
            'raw': bool(s.get('raw', False)),
            'raw_names': raw_names,
            'keep_order': bool(s.get('keep_order', False)),
            'profile': profile,
        })
    if not steps:
        raise ValueError('steps is empty')
    return steps
