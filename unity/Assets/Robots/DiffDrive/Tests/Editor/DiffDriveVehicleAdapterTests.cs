using System;
using System.Globalization;
using NUnit.Framework;
using Robots.DiffDrive.Vehicle;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveVehicleAdapterTests
    {
        [Test]
        public void FeedbackMath_EncoderRpmMatchesFirmwareUnits()
        {
            // ω = 2π rad/s（実回転 60 rpm）は、F=24 / P_true=20 の換算で 50 rpm と報告される
            Assert.AreEqual(50.0, DiffDriveVehicleFeedbackMath.EncoderRpm(2.0 * Math.PI, 20.0, 24.0, false), 1e-9);
            // 逆回転でも既定は大きさのみ
            Assert.AreEqual(50.0, DiffDriveVehicleFeedbackMath.EncoderRpm(-2.0 * Math.PI, 20.0, 24.0, false), 1e-9);
            // signedEnc のときだけ符号を写す
            Assert.AreEqual(-50.0, DiffDriveVehicleFeedbackMath.EncoderRpm(-2.0 * Math.PI, 20.0, 24.0, true), 1e-9);
            Assert.AreEqual(0.0, DiffDriveVehicleFeedbackMath.EncoderRpm(0.0, 20.0, 24.0, false), 1e-9);
        }

        [Test]
        public void FeedbackMath_EncoderRpmMatchesWheelModelEncLine()
        {
            // ファームウェアモデルを定常状態まで回し、ENC 行の値とアダプタ換算が一致すること
            var wheel = new VirtualPicoWheelModel();
            wheel.SetTarget(255, 255, 0.0);
            string enc = null;
            for (int i = 0; i < 40; i++) enc = wheel.Step();
            Assert.IsNotNull(enc);
            string[] parts = enc.Trim().Split(' ');
            Assert.AreEqual("ENC", parts[0]);
            double reported = double.Parse(parts[1], CultureInfo.InvariantCulture);
            double adapted = DiffDriveVehicleFeedbackMath.EncoderRpm(wheel.OmegaLeft, 20.0, 24.0, false);
            Assert.AreEqual(reported, adapted, 0.01);
        }

        [Test]
        public void FeedbackMath_YawAndGyroNegateUnity()
        {
            Assert.AreEqual(-90.0, DiffDriveVehicleFeedbackMath.RosYawDeg(Math.PI / 2.0), 1e-9);
            Assert.AreEqual(90.0, DiffDriveVehicleFeedbackMath.RosYawDeg(-Math.PI / 2.0), 1e-9);
            Assert.AreEqual(-90.0, DiffDriveVehicleFeedbackMath.RosGyroZDegPerSec(Math.PI / 2.0), 1e-9);
            Assert.AreEqual(0.0, DiffDriveVehicleFeedbackMath.RosYawDeg(0.0), 1e-9);
        }

        [Test]
        public void FeedbackBuffer_GoesStaleAfterMaxAge()
        {
            var buffer = new DiffDriveVehicleFeedbackBuffer();
            Assert.IsFalse(buffer.TryRead(0.0, 0.3, out _, out _, out _, out _));

            buffer.Update(10.0, 11.0, 12.0, 13.0, 1.0);
            Assert.IsTrue(buffer.TryRead(1.0, 0.3, out double l, out double r, out double y, out double g));
            Assert.AreEqual(10.0, l);
            Assert.AreEqual(11.0, r);
            Assert.AreEqual(12.0, y);
            Assert.AreEqual(13.0, g);
            Assert.IsTrue(buffer.TryRead(1.25, 0.3, out _, out _, out _, out _));  // 上限以内は新しい
            Assert.IsFalse(buffer.TryRead(1.5, 0.3, out _, out _, out _, out _));  // 3 周期を超えたら古い

            buffer.Clear();
            Assert.IsFalse(buffer.TryRead(1.0, 0.3, out _, out _, out _, out _));
        }

        [Test]
        public void Adapter_PassesWheelCommandThroughToVehicle()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                var adapter = vehicle.gameObject.AddComponent<DiffDriveVehicleAdapter>();
                adapter.vehicle = vehicle;

                adapter.SetWheelCommand(120, -60, 1.2, -0.6);
                Assert.AreEqual(1.2f, vehicle.leftWheel.AngularVelocityRadPerSec, 1e-6f);
                Assert.AreEqual(-0.6f, vehicle.rightWheel.AngularVelocityRadPerSec, 1e-6f);
                Assert.AreEqual(120, adapter.LastTargetLeft);
                Assert.AreEqual(-60, adapter.LastTargetRight);

                adapter.StopWheels();
                Assert.AreEqual(0f, vehicle.leftWheel.AngularVelocityRadPerSec, 1e-6f);
                Assert.AreEqual(0f, vehicle.rightWheel.AngularVelocityRadPerSec, 1e-6f);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Adapter_FeedbackReflectsVehicleState()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                var adapter = vehicle.gameObject.AddComponent<DiffDriveVehicleAdapter>();
                adapter.vehicle = vehicle;

                // 直進: 両輪 2π rad/s → ENC は 50 rpm、yaw と gz は 0
                vehicle.SetWheelAngularVelocity((float)(2.0 * Math.PI), (float)(2.0 * Math.PI));
                adapter.CaptureFeedback(1.0);
                Assert.IsTrue(adapter.TryGetMeasuredAt(1.0, out double encL, out double encR, out double yaw, out double gz));
                Assert.AreEqual(50.0, encL, 0.01);
                Assert.AreEqual(50.0, encR, 0.01);
                Assert.AreEqual(0.0, yaw, 0.01);
                Assert.AreEqual(0.0, gz, 0.01);

                // 右旋回（左輪 +1 / 右輪 -1）: Unity の yaw は増えるので、ROS の yaw と gz は負になる
                vehicle.SetWheelAngularVelocity(1f, -1f);
                vehicle.Advance(0.5f);
                Assert.Greater(vehicle.YawRad, 0f);
                adapter.CaptureFeedback(2.0);
                Assert.IsTrue(adapter.TryGetMeasuredAt(2.0, out encL, out encR, out yaw, out gz));
                Assert.Less(yaw, 0.0);
                Assert.Less(gz, 0.0);
                Assert.AreEqual(-(double)vehicle.YawRad * 180.0 / Math.PI, yaw, 0.01);
                Assert.AreEqual(60.0 / (2.0 * Math.PI) * 20.0 / 24.0, encL, 0.01);

                // 取り込みが止まれば、3 周期を超えた時点で古い値は返らない
                Assert.IsFalse(adapter.TryGetMeasuredAt(2.0 + 0.31, out _, out _, out _, out _));
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Adapter_FeedbackClearsWhenVehicleMissing()
        {
            var adapterObject = new GameObject("adapter_without_vehicle");
            try
            {
                var adapter = adapterObject.AddComponent<DiffDriveVehicleAdapter>();
                adapter.CaptureFeedback(1.0);
                Assert.IsFalse(adapter.TryGetMeasuredAt(1.0, out _, out _, out _, out _));
                Assert.IsFalse(adapter.HasFreshFeedback);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(adapterObject);
            }
        }
    }
}
