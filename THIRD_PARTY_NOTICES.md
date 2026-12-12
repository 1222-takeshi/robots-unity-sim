# Third-party notices

The root `LICENSE` (MIT) covers only the original code and documentation in this
repository. The materials below are third-party and keep their own licenses.

## SO-101 arm description (Apache License 2.0)

- Source: <https://github.com/TheRobotStudio/SO-ARM100>, commit
  `a758567c3978dfeefe282ede0500085a48fe8f78`
  (`Simulation/SO101/so101_new_calib.urdf` and the 13 STL meshes it references).
- License: Apache License 2.0. Full text:
  `unity/Assets/Robots/SO101/Urdf/LICENSE_SO-ARM100.txt`.
- Attribution, modifications and checksums:
  `unity/Assets/Robots/SO101/Urdf/NOTICE.md`, `unity/Assets/Robots/SO101/Urdf/SHA256SUMS`,
  `ros2_ws/src/so101_description/urdf/NOTICE.md`.
- `unity/Assets/Robots/SO101/Urdf/meshes/*.asset` are Unity mesh assets generated
  from those STL files and are covered by the same license.
- `ros2_ws/src/so101_description/` (URDF and the `meshes` symlink) is licensed
  Apache-2.0 for the same reason.

## Poly Haven assets (CC0 1.0)

Twelve assets (2 HDRIs, 10 models with diffuse and normal textures) under
`unity/Assets/ExternalAssets/PolyHaven/`, from <https://polyhaven.com/> (CC0,
<https://polyhaven.com/license>). No attribution is required; the source of each
asset is recorded in `docs/sim2real/asset_ledger.md`.

`empty_warehouse_01`, `hotel_room` (HDRI); `cardboard_box_01`, `metal_toolbox`,
`metal_jerrycan`, `barrel_03`, `Sofa_01`, `ArmChair_01`, `CoffeeTable_01`,
`dining_chair_02`, `Ottoman_01`, `wooden_crate_01` (models).

## Dependencies fetched at build time (not redistributed here)

Referenced by `unity/Packages/manifest.json` or the Dockerfiles and downloaded
from their upstream repositories under their own licenses: Unity ROS-TCP-Connector,
ROS-TCP-Endpoint and URDF-Importer (Unity Technologies), UnityGaussianSplatting
(Aras Pranckevičius), ROS 2 and foxglove_bridge. Check each upstream license before
redistributing builds.
