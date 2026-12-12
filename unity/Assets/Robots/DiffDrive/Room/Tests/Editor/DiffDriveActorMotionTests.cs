// 経路・停止時間・発火条件の仕様を固定する。
// docs/psim-lsim-dynamic-scenarios-design.md。
using NUnit.Framework;
using Robots.DiffDrive.Room;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveActorMotionTests
    {
        const float Tol = 0.0005f;

        static DiffDriveScenarioActor TwoPointActor(DiffDriveScenarioActorMode mode)
        {
            return new DiffDriveScenarioActor
            {
                mode = mode,
                speed = 1f,
                faceMotion = true,
                waypoints = new[]
                {
                    new DiffDriveScenarioWaypoint { at = Vector2.zero },
                    new DiffDriveScenarioWaypoint { at = new Vector2(0f, 2f) },
                },
            };
        }

        [Test]
        public void Once_InterpolatesAndStopsAtLastWaypoint()
        {
            var track = new DiffDriveActorTrack(TwoPointActor(DiffDriveScenarioActorMode.Once));
            AssertPose(track, -1, 0, Mathf.PI / 2);
            AssertPose(track, 0, 0, Mathf.PI / 2);
            AssertPose(track, 1, 1, Mathf.PI / 2);
            AssertPose(track, 2, 2, Mathf.PI / 2, true);
            AssertPose(track, 10, 2, Mathf.PI / 2, true);
        }

        [Test]
        public void Once_UsesArrivalSpeedOverrideAndKeepsHeadingDuringDwell()
        {
            var actor = TwoPointActor(DiffDriveScenarioActorMode.Once);
            actor.waypoints[1].hasSpeed = true;
            actor.waypoints[1].speed = 2f;
            actor.waypoints[1].dwell = 2f;
            var track = new DiffDriveActorTrack(actor);
            AssertPose(track, 0.5, 1, Mathf.PI / 2);
            AssertPose(track, 1, 2, Mathf.PI / 2);
            AssertPose(track, 2, 2, Mathf.PI / 2);
            AssertPose(track, 3, 2, Mathf.PI / 2, true);
        }

        [Test]
        public void Loop_ReturnsToFirstWaypointAndRepeats()
        {
            var actor = TwoPointActor(DiffDriveScenarioActorMode.Loop);
            // 先頭点の速度上書きは、先頭点へ戻る区間だけに適用する。
            actor.waypoints[0].hasSpeed = true;
            actor.waypoints[0].speed = 2f;
            actor.waypoints[0].dwell = 1f;
            var track = new DiffDriveActorTrack(actor);
            AssertPose(track, 0.5, 0, Mathf.PI / 2);
            AssertPose(track, 2, 1, Mathf.PI / 2);
            AssertPose(track, 3.5, 1, -Mathf.PI / 2);
            AssertPose(track, 4.5, 0, -Mathf.PI / 2);
            AssertPose(track, 5, 0, Mathf.PI / 2);
            AssertPose(track, 6, 1, Mathf.PI / 2);
        }

        [Test]
        public void Pingpong_ReversesThroughWaypointsInOrderAfterDwell()
        {
            var actor = TwoPointActor(DiffDriveScenarioActorMode.Pingpong);
            actor.waypoints = new[]
            {
                actor.waypoints[0],
                actor.waypoints[1],
                new DiffDriveScenarioWaypoint { at = new Vector2(2f, 2f), dwell = 1f },
            };
            var track = new DiffDriveActorTrack(actor);
            AssertPose(track, 4.5, 2, 0, x: 2);
            AssertPose(track, 6, 2, Mathf.PI, x: 1);
            AssertPose(track, 8, 1, -Mathf.PI / 2);
            AssertPose(track, 10, 1, Mathf.PI / 2);
        }

        [Test]
        public void FaceMotionFalse_KeepsInitialYawOnReturn()
        {
            var actor = TwoPointActor(DiffDriveScenarioActorMode.Pingpong);
            actor.faceMotion = false;
            actor.hasInitialYaw = true;
            actor.initialYaw = 0.75f;
            var track = new DiffDriveActorTrack(actor);
            AssertPose(track, 0, 0, 0.75f);
            AssertPose(track, 3, 1, 0.75f);
            actor.hasInitialYaw = false;
            AssertPose(new DiffDriveActorTrack(actor), 3, 1, Mathf.PI / 2);
        }

        [TestCase(true, 0.75f)]
        [TestCase(false, 0f)]
        public void SingleWaypoint_StaysAtInitialPose(bool hasInitialYaw, float expectedYaw)
        {
            var actor = new DiffDriveScenarioActor
            {
                faceMotion = true,
                hasInitialYaw = hasInitialYaw,
                initialYaw = 0.75f,
                waypoints = new[] { new DiffDriveScenarioWaypoint { at = new Vector2(1f, 2f) } },
            };
            var track = new DiffDriveActorTrack(actor);
            AssertPose(track, -1, 2, expectedYaw, x: 1);
            AssertPose(track, 8, 2, expectedYaw, true, x: 1);
        }

        [Test]
        public void DoorPanel_OpensAndClosesAtDeclaredSpeed()
        {
            var open = new Vector2(2f, 0f);
            var panel = new DiffDriveDoorPanelMotion(Vector2.zero, open, 0.5f);
            Assert.AreEqual(Vector2.zero, panel.Position);
            Assert.IsFalse(panel.IsOpen);
            Assert.IsFalse(panel.IsMoving);

            panel.SetOpen(true);
            Assert.IsTrue(panel.IsOpen);
            Assert.IsTrue(panel.IsMoving);
            panel.Advance(1);
            Assert.AreEqual(new Vector2(0.5f, 0f), panel.Position);
            panel.Advance(5);
            Assert.AreEqual(open, panel.Position);
            Assert.IsFalse(panel.IsMoving);

            panel.SetOpen(false);
            Assert.IsFalse(panel.IsOpen);
            panel.Advance(1);
            Assert.AreEqual(new Vector2(1.5f, 0f), panel.Position);
            Assert.IsTrue(panel.IsMoving);
            panel.Advance(3);
            Assert.AreEqual(Vector2.zero, panel.Position);
            Assert.IsFalse(panel.IsMoving);
        }

        [TestCase(0)]
        [TestCase(-1)]
        public void TimeDue_FiresOnceWithoutPositiveRepeatInterval(double repeatEvery)
        {
            Assert.IsFalse(DiffDriveTriggerMath.TimeDue(30, repeatEvery, 29.9, 0));
            Assert.IsTrue(DiffDriveTriggerMath.TimeDue(30, repeatEvery, 30, 0));
            Assert.IsFalse(DiffDriveTriggerMath.TimeDue(30, repeatEvery, 40, 1));
        }

        [Test]
        public void TimeDue_RepeatsFromScheduledTime()
        {
            Assert.IsTrue(DiffDriveTriggerMath.TimeDue(30, 2, 30.1, 0));
            Assert.IsFalse(DiffDriveTriggerMath.TimeDue(30, 2, 31.99, 1));
            Assert.IsTrue(DiffDriveTriggerMath.TimeDue(30, 2, 32, 1));
            Assert.IsFalse(DiffDriveTriggerMath.TimeDue(30, 2, 33.99, 2));
            Assert.IsTrue(DiffDriveTriggerMath.TimeDue(30, 2, 34, 2));
        }

        [TestCase(0.5f, true)]
        [TestCase(1f, true)]
        [TestCase(1.01f, false)]
        public void EgoWithin_IncludesCircleBoundary(float offset, bool expected)
        {
            var center = new Vector2(2f, -3f);
            Assert.AreEqual(expected,
                DiffDriveTriggerMath.EgoWithin(center, 1f, center + new Vector2(0f, offset)));
        }

        static void AssertPose(DiffDriveActorTrack track, double time, float y, float yaw,
            bool finished = false, float x = 0)
        {
            track.PoseAt(time, out var position, out float actualYaw, out bool actualFinished);
            Assert.AreEqual(x, position.x, Tol, $"t={time}: x");
            Assert.AreEqual(y, position.y, Tol, $"t={time}: y");
            Assert.AreEqual(yaw, actualYaw, Tol, $"t={time}: yaw");
            Assert.AreEqual(finished, actualFinished, $"t={time}: finished");
        }
    }
}
