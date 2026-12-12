"""so101_hardware（このツリーの ros2_ws/src/so101_hardware）に対する適合試験。

so101_hardware を import できないとき（ビルドしていないとき）は、全部 skip する。
そのため、パッケージがビルドから外れると全件 skip のまま静かに通ってしまう。全件 skip の実行は合格ではないので、
実行時はテストが実際に走ったことを確認すること。
colcon test の収集からは setup.cfg の testpaths（test のみ）で外し、tools/sim2real/it_conformance.sh から pytest で明示指定して実行する。
合否は requirements.md の R-02, R-03, R-06, R-23 の基準そのまま。結果を見て基準は動かさない。
"""
import os
import sys

import pytest

sys.path.insert(0, os.environ.get('S2R_TOOLS', '/repo/tools/sim2real'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

try:
    import so101_hardware  # noqa: F401
    HAVE_ARM = True
except ImportError:
    HAVE_ARM = False


def pytest_collection_modifyitems(config, items):
    if HAVE_ARM:
        return
    skip = pytest.mark.skip(reason='so101_hardware is not built (in-tree package: ros2_ws/src/so101_hardware); skipped checks are not a pass')
    for it in items:
        it.add_marker(skip)
