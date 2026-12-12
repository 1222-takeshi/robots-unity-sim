"""driver node の安全処理（ROS に依存しない部品）。requirements.md の R-06 に対応する。

  sanitize()          NaN/Inf と未知の名前を捨てる（捨てた指令は鮮度も更新しない）
  require_limits()    real は較正済みで、位置・速度の上限が全部あるときだけ起動する（なければ ConfigError → 終了コード 1）
  CommandGuard        指令の鮮度。受信時刻で見る。期限切れで安全値を返す。期限より古い stamp の指令は捨てる
  Gate                状態: WAIT（出力を止めて待つ）→ ACTIVE → FAULT。FAULT から自動では戻らない
  IoGuard             I/O の時間上限（1 回 ≤ 周期の 2 倍）と再試行（≤ 3 回）。超えたら on_fault を呼ぶ
"""
import math
import threading
import time
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout

WAIT, ACTIVE, FAULT = 'WAIT', 'ACTIVE', 'FAULT'


class ConfigError(ValueError):
    """安全に動かすための設定が足りない（終了コード 1）。"""


class IoFault(RuntimeError):
    pass


def sanitize(names, values, known):
    """({name: float}, [捨てた名前]) を返す。未知の名前と有限でない値を捨てる。"""
    accepted, ignored = {}, []
    for n, v in zip(names, values):
        try:
            x = float(v)
        except (TypeError, ValueError):
            ignored.append(n)
            continue
        if n in known and math.isfinite(x):
            accepted[n] = x
        else:
            ignored.append(n)
    return accepted, ignored


def require_limits(names, position=None, max_velocity=None, calibrated=True, stop_rationale=True,
                   need_position=True):
    """real の起動条件。足りなければ ConfigError。position = {name: (lo, hi)}、max_velocity = {name: v}。"""
    problems = []
    if not calibrated:
        problems.append("calibrated: false")
    if not stop_rationale:
        problems.append('no stop-deadline rationale document (design.md section 3)')
    for n in names:
        if need_position:
            lim = (position or {}).get(n)
            if lim is None or not all(math.isfinite(x) for x in lim) or not lim[0] < lim[1]:
                problems.append(f'{n}: position range missing')
        v = (max_velocity or {}).get(n)
        if v is None or not math.isfinite(v) or not v > 0:
            problems.append(f'{n}: max_velocity missing')
    if problems:
        raise ConfigError('real mode refused: ' + '; '.join(problems))


def clamp(x, lo, hi):
    return min(max(x, lo), hi)


class CommandGuard:
    """指令の鮮度と値の保持。safe_value は期限切れのときに使う値（速度 0、effort 0 など）。"""

    def __init__(self, keys, timeout_s, safe_value=0.0, clock=time.monotonic, limits=None):
        if not timeout_s > 0:
            raise ValueError('timeout_s must be > 0')
        self.keys, self.timeout_s, self.clock = list(keys), timeout_s, clock
        self.safe_value = safe_value
        self.limits = limits or {}      # key -> (lo, hi)
        self.values = {k: safe_value for k in self.keys}
        self.last_valid = None          # 最後に有効な指令を受けた時刻

    def command(self, names, values, stamp_age_s=None):
        """(受理した名前, 捨てた名前, 理由)。stamp_age_s が timeout_s を超える指令は丸ごと捨てる。"""
        if stamp_age_s is not None and stamp_age_s > self.timeout_s:
            return [], list(names), 'stale stamp'
        accepted, ignored = sanitize(names, values, self.keys)
        for k, v in accepted.items():
            lo, hi = self.limits.get(k, (-math.inf, math.inf))
            self.values[k] = clamp(v, lo, hi)
        if accepted:
            self.last_valid = self.clock()
        return list(accepted), ignored, 'invalid' if ignored else ''

    def expired(self):
        return self.last_valid is None or self.clock() - self.last_valid > self.timeout_s

    def current(self):
        """適用する値。期限切れなら安全値（受けた値は捨てる。期限後に戻った指令は新しい値だけが効く）。"""
        if self.expired():
            self.values = {k: self.safe_value for k in self.keys}
        return dict(self.values)


class Gate:
    """WAIT → ACTIVE → FAULT。enabled が False の間は ACTIVE にならない。FAULT は再起動まで戻らない。"""

    def __init__(self, enabled):
        self.enabled = enabled
        self.state = WAIT
        self.reason = ''

    def on_valid_command(self):
        """WAIT から ACTIVE に上がる瞬間だけ True（呼び出し側が「現在位置を書いてからトルク ON」をする）。"""
        if self.state == WAIT and self.enabled:
            self.state = ACTIVE
            return True
        return False

    def fault(self, reason):
        if self.state != FAULT:
            self.state, self.reason = FAULT, reason

    @property
    def output_allowed(self):
        return self.state == ACTIVE


class IoGuard:
    """I/O を別スレッドで呼び、timeout_s を超えたら（ハング）即 fault。OSError は retries 回まで再試行する。

    fault が起きたら on_fault(reason) を 1 回だけ呼ぶ（トルク OFF など。on_fault 自体の失敗は握りつぶさず reason に足す）。
    """

    def __init__(self, timeout_s, retries=3, on_fault=None, fault_timeout_s=0.05):
        self.timeout_s, self.retries, self.on_fault = timeout_s, retries, on_fault
        self.fault_timeout_s = fault_timeout_s
        self.faulted = None
        self._lock = threading.Lock()
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='io')
        self.fault_latency_s = None

    def call(self, fn, *args):
        if self.faulted:
            raise IoFault(self.faulted)
        t0 = time.monotonic()
        last = None
        for _ in range(self.retries):
            fut = self._pool.submit(fn, *args)
            try:
                return fut.result(timeout=self.timeout_s)
            except FutureTimeout:
                self._fault(f'I/O hung > {self.timeout_s * 1000:.0f} ms', t0)
                break
            except OSError as e:
                last = e
        else:
            self._fault(f'I/O failed {self.retries} times: {last!r}', t0)
        raise IoFault(self.faulted)

    def _fault(self, reason, t0):
        with self._lock:
            if self.faulted:
                return
            self.faulted = reason
        if self.on_fault:
            # ハング中のスレッドとは別のスレッドで試みる（同じ worker は塞がっている）
            done = threading.Event()
            err = []

            def run():
                try:
                    self.on_fault(reason)
                except Exception as e:   # noqa: BLE001  切断など。理由に足して記録する
                    err.append(repr(e))
                finally:
                    done.set()
            threading.Thread(target=run, daemon=True).start()
            if not done.wait(self.fault_timeout_s):
                err.append('fault action timed out')
            if err:
                self.faulted += ' | fault action: ' + '; '.join(err)
        self.fault_latency_s = time.monotonic() - t0

    def close(self):
        self._pool.shutdown(wait=False, cancel_futures=True)
