using System;
using NUnit.Framework;
using Robots.DiffDrive.Vehicle;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveMotorModelTests
    {
        const float Tol = 0.001f;

        [Test]
        public void MotorModel_DefaultIsIdeal_CommandPassesThroughImmediately()
        {
            var model = new DiffDriveMotorModel();
            Assert.IsTrue(model.IsIdeal);
            Assert.AreEqual(1f, model.Gain, Tol);
            Assert.AreEqual(0f, model.DeadbandRadPerSec, Tol);
            Assert.AreEqual(0f, model.TimeConstantSec, Tol);

            model.SetCommand(3f);
            Assert.AreEqual(3f, model.TargetRadPerSec, Tol);
            Assert.AreEqual(3f, model.ActualRadPerSec, Tol);
            Assert.AreEqual(3f, model.Advance(0.1f), Tol);

            model.SetCommand(0f);
            Assert.AreEqual(0f, model.ActualRadPerSec, Tol);
        }

        [Test]
        public void MotorModel_GainScalesCommand()
        {
            var model = new DiffDriveMotorModel();
            model.Configure(1.2f, 0f, 0f);
            model.SetCommand(2f);
            Assert.AreEqual(2.4f, model.TargetRadPerSec, Tol);
            Assert.AreEqual(2.4f, model.ActualRadPerSec, Tol);

            model.SetCommand(-2f);
            Assert.AreEqual(-2.4f, model.ActualRadPerSec, Tol);
        }

        [Test]
        public void MotorModel_DeadbandBlocksAtAndBelowThreshold()
        {
            var model = new DiffDriveMotorModel();
            model.Configure(1f, 0.5f, 0f);

            model.SetCommand(0.5f);
            Assert.AreEqual(0f, model.ActualRadPerSec, Tol);
            model.SetCommand(-0.5f);
            Assert.AreEqual(0f, model.ActualRadPerSec, Tol);
            model.SetCommand(0.4f);
            Assert.AreEqual(0f, model.ActualRadPerSec, Tol);
            model.SetCommand(0.6f);
            Assert.AreEqual(0.6f, model.ActualRadPerSec, Tol);
        }

        [Test]
        public void MotorModel_FirstOrderLagApproachesTargetWithoutOvershoot()
        {
            var model = new DiffDriveMotorModel();
            model.Configure(1f, 0f, 0.5f);
            model.SetCommand(2f);
            Assert.AreEqual(0f, model.ActualRadPerSec, Tol);

            float previous = 0f;
            for (int i = 0; i < 10; i++)
            {
                float actual = model.Advance(0.05f);
                Assert.GreaterOrEqual(actual, previous);
                Assert.LessOrEqual(actual, 2f);
                previous = actual;
            }
            // 0.5 秒 = 時定数 1 つぶん経過後は 2 * (1 - e^-1) に一致する。
            Assert.AreEqual(2f * (1f - (float)Math.Exp(-1.0)), model.ActualRadPerSec, Tol);

            for (int i = 0; i < 190; i++) model.Advance(0.05f);
            Assert.AreEqual(2f, model.ActualRadPerSec, Tol);
        }

        [Test]
        public void MotorModel_LagDecaysTowardZeroAfterStopCommand()
        {
            var model = new DiffDriveMotorModel();
            model.Configure(1f, 0f, 0.25f);
            model.SetCommand(2f);
            for (int i = 0; i < 100; i++) model.Advance(0.05f);
            Assert.AreEqual(2f, model.ActualRadPerSec, Tol);

            model.SetCommand(0f);
            Assert.AreEqual(2f, model.ActualRadPerSec, Tol);
            float afterOneTau = 0f;
            for (int i = 0; i < 5; i++) afterOneTau = model.Advance(0.05f);
            Assert.AreEqual(2f * (float)Math.Exp(-1.0), afterOneTau, 0.01f);
            for (int i = 0; i < 200; i++) model.Advance(0.05f);
            Assert.AreEqual(0f, model.ActualRadPerSec, Tol);
        }

        [Test]
        public void MotorModel_InvalidParametersThrow()
        {
            var model = new DiffDriveMotorModel();
            Assert.Throws<ArgumentOutOfRangeException>(() => model.Configure(0f, 0f, 0f));
            Assert.Throws<ArgumentOutOfRangeException>(() => model.Configure(-1f, 0f, 0f));
            Assert.Throws<ArgumentOutOfRangeException>(() => model.Configure(1f, -0.1f, 0f));
            Assert.Throws<ArgumentOutOfRangeException>(() => model.Configure(1f, 0f, -0.1f));
            Assert.Throws<ArgumentOutOfRangeException>(() => model.Configure(float.NaN, 0f, 0f));
            Assert.Throws<ArgumentOutOfRangeException>(() => model.SetCommand(float.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => model.Advance(-0.1f));
        }

        [Test]
        public void Vehicle_DefaultMotorParameters_AreIdeal()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                Assert.AreEqual(1f, vehicle.leftWheel.motorGain, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.motorDeadbandRadPerSec, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.motorTimeConstantSec, Tol);
                Assert.IsTrue(vehicle.leftWheel.MotorModel.IsIdeal);
                Assert.IsTrue(vehicle.rightWheel.MotorModel.IsIdeal);

                vehicle.SetWheelAngularVelocity(2f, 2f);
                Assert.AreEqual(2f, vehicle.leftWheel.AngularVelocityRadPerSec, Tol);
                vehicle.Advance(0.5f);
                Assert.AreEqual(1f, vehicle.leftWheel.AngleRad, Tol);
                Assert.AreEqual(0f, vehicle.YawRad, Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Vehicle_GainDifference_CurvesStraightDriveTowardSlowerSide()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                vehicle.leftWheel.motorGain = 1.0f;
                vehicle.rightWheel.motorGain = 0.8f;
                vehicle.SetWheelAngularVelocity(2f, 2f);
                Assert.AreEqual(2f, vehicle.leftWheel.AngularVelocityRadPerSec, Tol);
                Assert.AreEqual(1.6f, vehicle.rightWheel.AngularVelocityRadPerSec, Tol);

                for (int i = 0; i < 20; i++) vehicle.Advance(0.05f);
                Assert.Greater(vehicle.leftWheel.AngleRad, vehicle.rightWheel.AngleRad);
                // 右車輪が遅いと車体は右へ曲がる（Unity の yaw が増える）方向になる。
                Assert.Greater(vehicle.YawRad, 0.05f);
                Assert.Greater(vehicle.transform.localPosition.x, 0f);
                Assert.Greater(vehicle.transform.localPosition.z, 0f);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Vehicle_Deadband_BlocksSmallCommandOnBothWheels()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                vehicle.leftWheel.motorDeadbandRadPerSec = 1.0f;
                vehicle.rightWheel.motorDeadbandRadPerSec = 1.0f;
                vehicle.SetWheelAngularVelocity(0.5f, 0.5f);
                for (int i = 0; i < 10; i++) vehicle.Advance(0.05f);

                Assert.AreEqual(0f, vehicle.leftWheel.AngularVelocityRadPerSec, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.AngleRad, Tol);
                Assert.AreEqual(0f, vehicle.rightWheel.AngleRad, Tol);
                Assert.AreEqual(0f, vehicle.transform.localPosition.x, Tol);
                Assert.AreEqual(0f, vehicle.transform.localPosition.z, Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Vehicle_TimeConstantDifference_ResponsesDivergeThenConverge()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                vehicle.leftWheel.motorTimeConstantSec = 0f;
                vehicle.rightWheel.motorTimeConstantSec = 0.4f;
                vehicle.SetWheelAngularVelocity(2f, 2f);
                Assert.AreEqual(2f, vehicle.leftWheel.AngularVelocityRadPerSec, Tol);
                Assert.AreEqual(0f, vehicle.rightWheel.AngularVelocityRadPerSec, Tol);

                for (int i = 0; i < 10; i++) vehicle.Advance(0.02f);
                Assert.Greater(vehicle.leftWheel.AngleRad, vehicle.rightWheel.AngleRad);
                Assert.Less(vehicle.rightWheel.AngularVelocityRadPerSec,
                    vehicle.leftWheel.AngularVelocityRadPerSec);

                for (int i = 0; i < 240; i++) vehicle.Advance(0.02f);
                Assert.AreEqual(vehicle.leftWheel.AngularVelocityRadPerSec,
                    vehicle.rightWheel.AngularVelocityRadPerSec, 0.01f);
                Assert.AreEqual(2f, vehicle.rightWheel.AngularVelocityRadPerSec, 0.01f);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }
    }
}
