using NUnit.Framework;
using Robots.DiffDrive.Vehicle;
using Robots.DiffDrive.Vehicle.Editor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveVehicleTests
    {
        const float Tol = 0.0005f;

        [Test]
        public void UrdfDimensions_MatchSourceValues()
        {
            var d = DiffDriveVehicleDimensions.UrdfDefaults;
            Assert.AreEqual(0.20f, d.chassisLength, Tol);
            Assert.AreEqual(0.15f, d.chassisWidth, Tol);
            Assert.AreEqual(0.04f, d.chassisHeight, Tol);
            Assert.AreEqual(0.12873f, d.wheelSeparation, Tol);
            Assert.AreEqual(0.067183f, d.wheelDiameter, Tol);
            Assert.AreEqual(0.0335915f, d.WheelRadius, Tol);
            Assert.AreEqual(0.024567f, d.wheelWidth, Tol);
            Assert.IsTrue(d.TryValidate(out string error), error);
        }

        [Test]
        public void UrdfPositions_ConvertRosAxesToUnityAxes()
        {
            var d = DiffDriveVehicleDimensions.UrdfDefaults;
            AssertVectorNear(new Vector3(-0.064365f, 0f, 0f), d.LeftWheelPosition);
            AssertVectorNear(new Vector3(0.064365f, 0f, 0f), d.RightWheelPosition);
            AssertVectorNear(new Vector3(0f, -0.0185915f, 0.08f), d.CasterPosition);
            AssertVectorNear(new Vector3(0f, -0.0335915f, 0f), d.BaseFootprintPosition);
            AssertVectorNear(Vector3.zero, d.ImuPosition);
            AssertVectorNear(new Vector3(0f, 0.05f, 0.05f), d.LaserPosition);
            AssertVectorNear(new Vector3(-2f, 3f, 1f), DiffDriveVehicleDimensions.RosToUnity(new Vector3(1f, 2f, 3f)));
        }

        [Test]
        public void Kinematics_StraightLine()
        {
            var position = new Vector3(0f, 0.0336f, 0f);
            float yaw = 0f;
            DiffDriveKinematics.Integrate(ref position, ref yaw, 0.1f, 0.1f, 0.1287f, 2f);
            AssertVectorNear(new Vector3(0f, 0.0336f, 0.2f), position);
            Assert.AreEqual(0f, yaw, Tol);
        }

        [Test]
        public void Kinematics_InPlaceRotationDoesNotTranslate()
        {
            var position = Vector3.zero;
            float yaw = 0f;
            DiffDriveKinematics.Integrate(ref position, ref yaw, -0.1f, 0.1f, 0.1287f, 0.5f);
            AssertVectorNear(Vector3.zero, position);
            Assert.Less(yaw, 0f);
            Assert.AreEqual(-0.2f / 0.1287f * 0.5f, yaw, 0.001f);
        }

        [Test]
        public void Kinematics_RightWheelFasterTurnsTowardUnityLeft()
        {
            DiffDriveKinematics.BodyVelocity(0.1f, 0.2f, 0.1287f,
                out float forward, out float yawRate);
            Assert.AreEqual(0.15f, forward, Tol);
            Assert.Less(yawRate, 0f);
        }

        [Test]
        public void Kinematics_ArcIntegration()
        {
            var position = Vector3.zero;
            float yaw = 0f;
            DiffDriveKinematics.Integrate(ref position, ref yaw, 0f, 0.1287f, 0.1287f, 1f);
            Assert.AreEqual(-1f, yaw, 0.001f);
            Assert.AreEqual(-0.0296f, position.x, 0.001f);
            Assert.AreEqual(0.0542f, position.z, 0.001f);
        }

        [Test]
        public void Builder_CreatesUrdfHierarchy()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                Assert.AreEqual(DiffDriveVehicleBuilder.RootName, vehicle.name);
                Assert.AreEqual(0.0336f, vehicle.transform.localPosition.y, Tol);
                Assert.IsTrue(DiffDriveVehicleChecks.TryValidate(vehicle, out string error), error);
                Assert.AreSame(vehicle.transform, vehicle.laserFrame.parent);
                Assert.AreEqual("laser_frame", vehicle.laserFrame.name);
                AssertVectorNear(new Vector3(0f, 0.05f, 0.05f), vehicle.laserFrame.localPosition);
                Assert.IsNotNull(vehicle.transform.Find("Chassis"));
                Assert.IsNotNull(vehicle.transform.Find("caster"));
            }
            finally
            {
                Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void VehicleAdvance_SeparatesWheelRotationFromBodyMotion()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                vehicle.SetWheelSurfaceSpeed(0.067183f, 0.067183f);
                vehicle.Advance(0.5f);
                Assert.AreEqual(2f, vehicle.leftWheel.AngularVelocityRadPerSec, Tol);
                Assert.AreEqual(1f, vehicle.leftWheel.AngleRad, Tol);
                Assert.AreEqual(1f, vehicle.rightWheel.AngleRad, Tol);
                Assert.AreEqual(0f, vehicle.transform.localPosition.x, Tol);
                Assert.AreEqual(0.0335915f, vehicle.transform.localPosition.z, Tol);
            }
            finally
            {
                Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void WheelReset_RestoresInitialRotationAndStops()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                vehicle.SetWheelSurfaceSpeed(0.0672f, 0.0672f);
                vehicle.Advance(0.25f);
                vehicle.ResetMotionState();
                Assert.AreEqual(0f, vehicle.leftWheel.AngleRad, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.AngularVelocityRadPerSec, Tol);
                Assert.AreEqual(Quaternion.identity, vehicle.leftWheel.transform.localRotation);
            }
            finally
            {
                Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void SetupBuildVehicle_RerunReplacesExistingVehicle()
        {
            try
            {
                DiffDriveVehicleSetup.BuildVehicle();
                var first = FindSceneVehicle();
                Assert.IsNotNull(first);

                DiffDriveVehicleSetup.BuildVehicle();

                Assert.AreEqual(1, CountSceneVehicles());
                Assert.IsTrue(first == null, "置き換え前の車体が残っています");
                var rebuilt = FindSceneVehicle();
                Assert.IsNotNull(rebuilt);
                Assert.IsTrue(DiffDriveVehicleChecks.TryValidate(rebuilt, out string error), error);
            }
            finally
            {
                foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
                    if (root.GetComponent<DiffDriveVehicle>() != null)
                        Object.DestroyImmediate(root);
            }
        }

        static DiffDriveVehicle FindSceneVehicle()
        {
            foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
            {
                var vehicle = root.GetComponent<DiffDriveVehicle>();
                if (vehicle != null) return vehicle;
            }
            return null;
        }

        static int CountSceneVehicles()
        {
            int count = 0;
            foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
                if (root.GetComponent<DiffDriveVehicle>() != null) count++;
            return count;
        }

        static void AssertVectorNear(Vector3 expected, Vector3 actual)
        {
            Assert.AreEqual(expected.x, actual.x, Tol, "x");
            Assert.AreEqual(expected.y, actual.y, Tol, "y");
            Assert.AreEqual(expected.z, actual.z, Tol, "z");
        }
    }
}
