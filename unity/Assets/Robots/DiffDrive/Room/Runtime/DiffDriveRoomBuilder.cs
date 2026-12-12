// 動的配置は docs/psim-lsim-dynamic-scenarios-design.mdに従う。
// 床・4面の壁・四隅マーカー・スタート線をコードから作る。
// シナリオを指定すると、障害物・間仕切りもあわせて作る
// （定義は DiffDriveScenario、正本は diff-drive-robot の
// tools/sim_eval/scenarios/ の YAML）。
// 壁・マーカーの名前はこのビルダーの向きの呼び名（Unity の +z を北、
// +x を東とする）で、システム共通の座標変換（Unity = (-map y, ·, map x)、
// README 参照）での map フレームの方位とは回転して対応する。部屋は
// 正方形で壁・マーカーの幾何は回転対称のため、計測への影響はない。
// シナリオ物体だけは map フレームの登録位置どおりに置く必要があるため、
// 共通の変換で配置する（下記）。
// すべての壁と床は Cube の Collider を残し、
// 後段の LiDAR Raycast がそのまま当たる形にする。
using System;
using System.Collections.Generic;
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    public static class DiffDriveRoomBuilder
    {
        public const string RootName = "DiffDriveRoom";
        public const string FloorName = "Floor";
        public const string NorthWallName = "Wall_North";
        public const string SouthWallName = "Wall_South";
        public const string EastWallName = "Wall_East";
        public const string WestWallName = "Wall_West";
        public const string LandmarksName = "Landmarks";
        public const string StartLineName = "StartLine";
        public const string ScenarioObjectsName = "ScenarioObjects";
        public const string ScenarioActorsName = "ScenarioActors";

        static readonly Color FloorColor = new Color(0.35f, 0.35f, 0.35f, 1f);
        static readonly Color WallColor = new Color(0.78f, 0.78f, 0.74f, 1f);
        static readonly Color[] LandmarkColors =
        {
            new Color(0.9f, 0.15f, 0.1f, 1f),
            new Color(0.1f, 0.65f, 0.2f, 1f),
            new Color(0.1f, 0.3f, 0.95f, 1f),
            new Color(0.95f, 0.8f, 0.1f, 1f),
        };

        public static DiffDriveRoom Build(DiffDriveRoomDimensions dimensions, Transform parent = null)
        {
            return Build(dimensions, DiffDriveScenarioKind.Plain, parent);
        }

        public static DiffDriveRoom Build(
            DiffDriveRoomDimensions dimensions,
            DiffDriveScenarioKind scenario,
            Transform parent = null)
        {
            if (!dimensions.TryValidate(out string error))
                throw new ArgumentException(error, nameof(dimensions));

            var root = new GameObject(RootName);
            root.transform.SetParent(parent, false);
            root.transform.localPosition = Vector3.zero;
            root.transform.localRotation = Quaternion.identity;
            root.transform.localScale = Vector3.one;

            float halfWidth = dimensions.innerWidth * 0.5f;
            float halfDepth = dimensions.innerDepth * 0.5f;
            float wallCenter = dimensions.wallThickness * 0.5f;

            Transform floor = CreateCube(FloorName, root.transform,
                new Vector3(0f, -dimensions.floorThickness * 0.5f, 0f),
                new Vector3(dimensions.OuterWidth, dimensions.floorThickness, dimensions.OuterDepth),
                FloorColor).transform;

            Transform northWall = CreateCube(NorthWallName, root.transform,
                new Vector3(0f, dimensions.wallHeight * 0.5f, halfDepth + wallCenter),
                new Vector3(dimensions.OuterWidth, dimensions.wallHeight, dimensions.wallThickness),
                WallColor).transform;
            Transform southWall = CreateCube(SouthWallName, root.transform,
                new Vector3(0f, dimensions.wallHeight * 0.5f, -halfDepth - wallCenter),
                new Vector3(dimensions.OuterWidth, dimensions.wallHeight, dimensions.wallThickness),
                WallColor).transform;
            Transform eastWall = CreateCube(EastWallName, root.transform,
                new Vector3(halfWidth + wallCenter, dimensions.wallHeight * 0.5f, 0f),
                new Vector3(dimensions.wallThickness, dimensions.wallHeight, dimensions.innerDepth),
                WallColor).transform;
            Transform westWall = CreateCube(WestWallName, root.transform,
                new Vector3(-halfWidth - wallCenter, dimensions.wallHeight * 0.5f, 0f),
                new Vector3(dimensions.wallThickness, dimensions.wallHeight, dimensions.innerDepth),
                WallColor).transform;

            var landmarksObject = new GameObject(LandmarksName);
            landmarksObject.transform.SetParent(root.transform, false);
            Transform landmarks = landmarksObject.transform;

            float markerInsetX = halfWidth - dimensions.markerWidth * 0.5f;
            float markerInsetZ = halfDepth - dimensions.markerWidth * 0.5f;
            CreateCube("Landmark_NorthEast", landmarks,
                new Vector3(markerInsetX, dimensions.markerHeight * 0.5f, markerInsetZ),
                new Vector3(dimensions.markerWidth, dimensions.markerHeight, dimensions.markerWidth),
                LandmarkColors[0]);
            CreateCube("Landmark_NorthWest", landmarks,
                new Vector3(-markerInsetX, dimensions.markerHeight * 0.5f, markerInsetZ),
                new Vector3(dimensions.markerWidth, dimensions.markerHeight, dimensions.markerWidth),
                LandmarkColors[1]);
            CreateCube("Landmark_SouthEast", landmarks,
                new Vector3(markerInsetX, dimensions.markerHeight * 0.5f, -markerInsetZ),
                new Vector3(dimensions.markerWidth, dimensions.markerHeight, dimensions.markerWidth),
                LandmarkColors[2]);
            CreateCube("Landmark_SouthWest", landmarks,
                new Vector3(-markerInsetX, dimensions.markerHeight * 0.5f, -markerInsetZ),
                new Vector3(dimensions.markerWidth, dimensions.markerHeight, dimensions.markerWidth),
                LandmarkColors[3]);

            CreateCube(StartLineName, landmarks,
                new Vector3(0f, 0.003f, 0f),
                new Vector3(dimensions.innerWidth * 0.25f, 0.006f, dimensions.markerWidth * 0.5f),
                LandmarkColors[3], false);

            // シナリオの物体（障害物・間仕切り）。表面は外壁と同じ単色の
            // 立方体とし、Collider は残す（LiDAR・超音波・カメラが当たる）。
            // 配置はシステム共通の座標変換（Unity = (-map y, ·, map x)）を
            // 使う。軸が入れ替わるため、Unity の x 方向には map の y 方向の
            // 寸法、z 方向には map の x 方向の寸法を置く。
            Transform scenarioObjects = null;
            var scenarioDefs = DiffDriveScenario.ObjectsFor(scenario);
            if (scenarioDefs.Count > 0)
            {
                var container = new GameObject(ScenarioObjectsName);
                container.transform.SetParent(root.transform, false);
                scenarioObjects = container.transform;
                foreach (var def in scenarioDefs)
                {
                    var cube = CreateCube(def.name, scenarioObjects,
                        new Vector3(-def.center.y, def.height * 0.5f, def.center.x),
                        new Vector3(def.size.y, def.height, def.size.x),
                        WallColor);
                    if (def.initiallyHidden)
                        cube.SetActive(false);
                }
            }

            Transform scenarioActors = null;
            var actors = DiffDriveScenario.ActorsFor(scenario);
            if (actors.Count > 0)
            {
                scenarioActors = new GameObject(ScenarioActorsName).transform;
                scenarioActors.SetParent(root.transform, false);
                var panels = new HashSet<string>();
                foreach (var doorway in DiffDriveScenario.DoorwaysFor(scenario))
                {
                    if (!string.IsNullOrEmpty(doorway.panel))
                        panels.Add(doorway.panel);
                }

                foreach (var actor in actors)
                {
                    var cube = CreateCube(actor.name, scenarioActors, Vector3.zero,
                        new Vector3(actor.size.y, actor.height, actor.size.x), WallColor);
                    bool isPanel = panels.Contains(actor.name);
                    float yaw = isPanel ? DiffDriveDynamicRuntime.PanelYaw(actor) : DiffDriveActorTrack.InitialYaw(actor);
                    DiffDriveDynamicRuntime.SetPose(cube.transform, actor.waypoints[0].at, actor.height, yaw);
                    if (!isPanel && actor.start.kind == DiffDriveScenarioActorStartKind.Hidden)
                        cube.SetActive(false);
                }
            }

            var room = root.AddComponent<DiffDriveRoom>();
            room.Configure(dimensions, floor, northWall, southWall, eastWall, westWall, landmarks,
                scenario, scenarioObjects, scenarioActors);
            if (actors.Count > 0 || DiffDriveScenario.EventsFor(scenario).Count > 0)
                root.AddComponent<DiffDriveDynamicRuntime>().Configure(scenario);
            return room;
        }

        static GameObject CreateCube(
            string name,
            Transform parent,
            Vector3 localPosition,
            Vector3 size,
            Color color,
            bool keepCollider = true)
        {
            var cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
            cube.name = name;
            cube.transform.SetParent(parent, false);
            cube.transform.localPosition = localPosition;
            cube.transform.localScale = size;
            var renderer = cube.GetComponent<Renderer>();
            if (renderer != null)
            {
                var material = new Material(Shader.Find("Standard"));
                material.color = color;
                renderer.sharedMaterial = material;
            }
            if (!keepCollider)
            {
                var collider = cube.GetComponent<Collider>();
                if (collider != null)
                {
                    if (Application.isPlaying) UnityEngine.Object.Destroy(collider);
                    else UnityEngine.Object.DestroyImmediate(collider);
                }
            }
            return cube;
        }
    }
}
