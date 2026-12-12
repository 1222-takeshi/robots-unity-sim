cmake_minimum_required(VERSION 3.8)
project(so101_description)
find_package(ament_cmake REQUIRED)

# urdf/ には URDF と、その変更点を書いた NOTICE.md がある
install(DIRECTORY urdf launch DESTINATION share/${PROJECT_NAME})

# meshes は unity/Assets/Robots/SO101/Urdf/meshes への相対シンボリックリンク（Mac / Linux 前提）。
# install(DIRECTORY meshes/) のままだと --symlink-install でリンク自体が share にコピーされてリンク切れになるので、
# 実体のパスに解決してから STL だけを入れる（Unity の .meta や Importer が作る .prefab などは入れない）。
get_filename_component(SO101_MESH_REAL "${CMAKE_CURRENT_SOURCE_DIR}/meshes" REALPATH)
if(NOT IS_DIRECTORY "${SO101_MESH_REAL}")
  # Windows で core.symlinks=false のまま clone すると、meshes はリンク先を書いたただのテキストファイルになる
  message(FATAL_ERROR "meshes がフォルダとして解決できません: ${SO101_MESH_REAL}（symlink が壊れているか、リポジトリ全体がマウントされていない。Mac/Linux で clone し、Docker ではリポジトリ全体をマウントする）")
endif()
file(GLOB SO101_STLS "${SO101_MESH_REAL}/*.stl")
list(LENGTH SO101_STLS SO101_STL_COUNT)
if(NOT SO101_STL_COUNT EQUAL 13)
  message(FATAL_ERROR "STL が ${SO101_STL_COUNT} 個です（13 個のはず）: ${SO101_MESH_REAL}")
endif()
install(FILES ${SO101_STLS} DESTINATION share/${PROJECT_NAME}/meshes)

# 出典とライセンス（Unity 側の Urdf/ にある原本を share/ に入れる）
get_filename_component(SO101_URDF_REAL "${SO101_MESH_REAL}" DIRECTORY)
install(FILES "${SO101_URDF_REAL}/LICENSE_SO-ARM100.txt" "${SO101_URDF_REAL}/NOTICE.md"
        DESTINATION share/${PROJECT_NAME})

ament_package()
