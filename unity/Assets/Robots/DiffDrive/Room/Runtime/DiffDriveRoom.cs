// 生成した室内コースへの参照を保持するルート。
// 壁・床・マーカーの生成は DiffDriveRoomBuilder、寸法は
// DiffDriveRoomDimensions に分け、LiDAR 側は Transform と Collider を使う。
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    public sealed class DiffDriveRoom : MonoBehaviour
    {
        public DiffDriveRoomDimensions dimensions = DiffDriveRoomDimensions.BuilderDefaults;
        public Transform floor;
        public Transform northWall;
        public Transform southWall;
        public Transform eastWall;
        public Transform westWall;
        public Transform landmarks;
        [Tooltip("生成時に使ったシナリオ。Plain は素の部屋（従来どおり）")]
        public DiffDriveScenarioKind scenario = DiffDriveScenarioKind.Plain;
        [Tooltip("シナリオの物体（障害物・間仕切り）の親。Plain のときは null")]
        public Transform scenarioObjects;
        [Tooltip("動的アクターの親。アクターがないときは null")]
        public Transform scenarioActors;

        public void Configure(
            DiffDriveRoomDimensions roomDimensions,
            Transform roomFloor,
            Transform roomNorthWall,
            Transform roomSouthWall,
            Transform roomEastWall,
            Transform roomWestWall,
            Transform roomLandmarks,
            DiffDriveScenarioKind roomScenario = DiffDriveScenarioKind.Plain,
            Transform roomScenarioObjects = null,
            Transform roomScenarioActors = null)
        {
            dimensions = roomDimensions;
            floor = roomFloor;
            northWall = roomNorthWall;
            southWall = roomSouthWall;
            eastWall = roomEastWall;
            westWall = roomWestWall;
            landmarks = roomLandmarks;
            scenario = roomScenario;
            scenarioObjects = roomScenarioObjects;
            scenarioActors = roomScenarioActors;
        }

        /// <summary>点が壁の内側の床面上にあるか。境界上も内側として扱う。</summary>
        public bool ContainsInnerPoint(Vector2 point)
        {
            return Mathf.Abs(point.x) <= dimensions.innerWidth * 0.5f &&
                   Mathf.Abs(point.y) <= dimensions.innerDepth * 0.5f;
        }
    }
}
