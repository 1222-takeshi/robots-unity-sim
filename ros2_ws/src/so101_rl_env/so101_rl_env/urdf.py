"""so101_description の URDF の場所を解決する（ROS 非依存）。

優先順位: 環境変数 SO101_URDF_PATH → ament の共有ディレクトリ →
ソースツリー内の相対位置（このファイルから見た隣のパッケージ）。
テストや計測スクリプトからは、引数で明示的に渡してもよい。
"""

import os
from pathlib import Path

URDF_FILENAME = 'so101_new_calib.urdf'


def default_urdf_path():
    env = os.environ.get('SO101_URDF_PATH')
    if env:
        return env
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('so101_description')
        return str(Path(share) / 'urdf' / URDF_FILENAME)
    except Exception:
        pass
    # ソースツリー: ros2_ws/src/so101_rl_env/so101_rl_env/urdf.py から
    # ros2_ws/src/so101_description/urdf/ を指す。
    candidate = (Path(__file__).resolve().parents[2]
                 / 'so101_description' / 'urdf' / URDF_FILENAME)
    if candidate.exists():
        return str(candidate)
    raise FileNotFoundError(
        'SO-101 URDF not found; set SO101_URDF_PATH or pass urdf_path')
