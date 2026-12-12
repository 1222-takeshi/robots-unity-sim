cmake_minimum_required(VERSION 3.8)
project(humanoid_description)
find_package(ament_cmake REQUIRED)

# urdf/ には URDF、launch/ には robot_state_publisher の起動ファイル、
# arm_template/ には腕テンプレート（URDF＋駆動特性＋較正テンプレート）がある
install(DIRECTORY urdf launch arm_template DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # URDF の幾何検査（リンク軸間距離が設計値と一致すること）
  ament_add_pytest_test(test_urdf_geometry test/test_urdf_geometry.py)
  # 腕テンプレートの形式確認（SO-101 と同じ関節契約の形式、実体化との一致）
  ament_add_pytest_test(test_arm_template test/test_arm_template.py)
endif()

ament_package()
