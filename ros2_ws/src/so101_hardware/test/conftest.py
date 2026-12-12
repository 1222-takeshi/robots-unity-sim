import os
import sys

# colcon を通さず pytest だけで動かすときに、パッケージを import できるようにする
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
