cmake_minimum_required(VERSION 3.8)
project(quadruped_description)
find_package(ament_cmake REQUIRED)

# urdf/ には URDF、launch/ には robot_state_publisher の起動ファイルがある
install(DIRECTORY urdf launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # URDF の幾何検査（リンク軸間距離が一次情報の L1 / L2 と一致すること）
  ament_add_pytest_test(test_urdf_geometry test/test_urdf_geometry.py)
endif()

ament_package()
