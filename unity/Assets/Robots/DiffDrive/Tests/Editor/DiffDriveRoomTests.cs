using NUnit.Framework;
using Robots.DiffDrive.Room;
using Robots.DiffDrive.Room.Editor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveRoomTests
    {
        const float Tol = 0.0005f;

        [Test]
        public void BuilderDefaults_AreValid()
        {
            var d = DiffDriveRoomDimensions.BuilderDefaults;
            Assert.IsTrue(d.TryValidate(out string error), error);
            Assert.AreEqual(d.innerWidth + d.wallThickness * 2f, d.OuterWidth, Tol);
            Assert.AreEqual(d.innerDepth + d.wallThickness * 2f, d.OuterDepth, Tol);
        }

        [Test]
        public void Builder_CreatesFloorWallsAndLandmarks()
        {
            var room = DiffDriveRoomBuilder.Build(DiffDriveRoomDimensions.BuilderDefaults);
            try
            {
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                Assert.AreEqual(5, room.landmarks.childCount);
                Assert.IsNotNull(room.landmarks.Find("Landmark_NorthEast"));
                Assert.IsNotNull(room.landmarks.Find("Landmark_NorthWest"));
                Assert.IsNotNull(room.landmarks.Find("Landmark_SouthEast"));
                Assert.IsNotNull(room.landmarks.Find("Landmark_SouthWest"));
                Assert.IsNotNull(room.landmarks.Find("StartLine"));
                Assert.IsNotNull(room.floor.GetComponent<Collider>());
                Assert.IsNotNull(room.northWall.GetComponent<Collider>());
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void Builder_WallInnerFacesMatchConfiguredInnerDimensions()
        {
            var dimensions = new DiffDriveRoomDimensions
            {
                innerWidth = 2.5f,
                innerDepth = 3.5f,
                wallHeight = 0.8f,
                wallThickness = 0.04f,
                floorThickness = 0.02f,
                markerWidth = 0.06f,
                markerHeight = 0.25f,
            };
            var room = DiffDriveRoomBuilder.Build(dimensions);
            try
            {
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                float northInner = room.northWall.localPosition.z - room.northWall.localScale.z * 0.5f;
                float eastInner = room.eastWall.localPosition.x - room.eastWall.localScale.x * 0.5f;
                Assert.AreEqual(1.75f, northInner, Tol);
                Assert.AreEqual(1.25f, eastInner, Tol);
                Assert.AreEqual(0f, room.floor.localPosition.y + room.floor.localScale.y * 0.5f, Tol);
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void ContainsInnerPoint_UsesWidthAndDepth()
        {
            var roomObject = new GameObject("room-test");
            try
            {
                var room = roomObject.AddComponent<DiffDriveRoom>();
                room.dimensions = DiffDriveRoomDimensions.BuilderDefaults;
                Assert.IsTrue(room.ContainsInnerPoint(new Vector2(2f, -2f)));
                Assert.IsFalse(room.ContainsInnerPoint(new Vector2(2.01f, 0f)));
                Assert.IsFalse(room.ContainsInnerPoint(new Vector2(0f, -2.01f)));
            }
            finally
            {
                Object.DestroyImmediate(roomObject);
            }
        }

        [Test]
        public void SetupBuildRoom_RerunReplacesExistingRoom()
        {
            try
            {
                DiffDriveRoomSetup.BuildRoom();
                var first = FindSceneRoom();
                Assert.IsNotNull(first);

                DiffDriveRoomSetup.BuildRoom();

                Assert.AreEqual(1, CountSceneRooms());
                Assert.IsTrue(first == null, "置き換え前の部屋が残っています");
                var rebuilt = FindSceneRoom();
                Assert.IsNotNull(rebuilt);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(rebuilt, out string error), error);
            }
            finally
            {
                foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
                    if (root.GetComponent<DiffDriveRoom>() != null)
                        Object.DestroyImmediate(root);
            }
        }

        static DiffDriveRoom FindSceneRoom()
        {
            foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
            {
                var room = root.GetComponent<DiffDriveRoom>();
                if (room != null) return room;
            }
            return null;
        }

        static int CountSceneRooms()
        {
            int count = 0;
            foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
                if (root.GetComponent<DiffDriveRoom>() != null) count++;
            return count;
        }
    }
}
