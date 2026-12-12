import os
import sys

# colcon を通さず pytest だけで動かすときに、パッケージを import できるようにする
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

# テスト用の ROS ドメインを分ける。colcon test はパッケージのテストを
# 並行に走らせるため、同じトピック名（/cmd_vel・/joint_commands）を使う
# quadruped_gait のノードテストと DDS で混線する（ci.yml の DDS 分離の
# コメントにある既知の混入と同じ構図）。rclpy の初期化前に環境変数で
# ドメインを変え、このパッケージのテストプロセス内だけを分離する。
os.environ['ROS_DOMAIN_ID'] = '73'
