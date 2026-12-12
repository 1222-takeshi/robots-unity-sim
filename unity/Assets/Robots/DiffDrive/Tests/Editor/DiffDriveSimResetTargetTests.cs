// DiffDrive の /sim/reset 受け手と、仮想 Pico コアのリセットの EditMode テスト。
// リセット後に車体の姿勢・車輪とモーターモデルの状態・仮想 Pico の内部状態が
// 初期値に戻ることを確認する（docs/sim_common/sim_reset.md の共通手順）。
using System.Collections;
using System.Text;
using NUnit.Framework;
using Robots.SimCommon;
using Robots.DiffDrive.Vehicle;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveSimResetTargetTests
    {
        const float Tol = 0.0005f;

        static byte[] Vel(int l, int r)
        {
            return Encoding.ASCII.GetBytes("VEL " + l + " " + r + "\n");
        }

        static void RunToEnd(IEnumerator it)
        {
            while (it.MoveNext()) { }
        }

        [Test]
        public void CoreReset_RestoresInitialState()
        {
            var core = new VirtualPicoCore(new VirtualPicoWheelModel(), new VirtualPicoBody(), 0.0);
            core.OnRx(Vel(120, 120), 0.0);
            for (int k = 1; k <= 20; k++) core.Tick(k * 0.1);
            Assert.AreEqual(20, core.Cycles);
            Assert.AreNotEqual(0.0, core.Body.X);
            Assert.AreEqual(120, core.TargetLeft);

            core.Reset(2.0);

            Assert.AreEqual(0, core.Cycles);
            Assert.AreEqual(0.0, core.VirtualTime);
            Assert.AreEqual(0.0, core.Body.X);
            Assert.AreEqual(0.0, core.Body.Y);
            Assert.AreEqual(0.0, core.Body.Yaw);
            Assert.AreEqual(0, core.TargetLeft);
            Assert.AreEqual(0, core.TargetRight);
            Assert.AreEqual(0.0, core.Wheel.OmegaLeft);
            Assert.AreEqual(0.0, core.Wheel.OmegaRight);
            Assert.AreEqual(0.0, core.Wheel.RampLeft);

            // リセット後は完全停止の扱い: ENC 行は出ず、IMU は yaw 0.00 / gz 0.00
            var lines = core.Tick(2.1);
            Assert.AreEqual(1, lines.Count);
            string[] parts = lines[0].Trim().Split(' ');
            Assert.AreEqual("IMU", parts[0]);
            Assert.AreEqual("0.00", parts[1]);
            Assert.AreEqual("0.00", parts[6]);
        }

        [Test]
        public void WheelModelReset_ClearsSignCarryAndMotion()
        {
            var wheel = new VirtualPicoWheelModel(quantize: true, signedEnc: true);
            wheel.SetTarget(-200, -200, 0.0);
            for (int i = 0; i < 10; i++) wheel.Step();
            Assert.Less(wheel.OmegaLeft, 0.0);

            wheel.Reset();

            Assert.AreEqual(0, wheel.TargetLeft);
            Assert.AreEqual(0, wheel.TargetRight);
            Assert.AreEqual(0.0, wheel.RampLeft);
            Assert.AreEqual(0.0, wheel.OmegaLeft);
            Assert.AreEqual(0.0, wheel.OmegaRight);
            // 完全停止中は ENC 行を送らない（リセット直後も同じ）
            Assert.IsNull(wheel.Step());
        }

        [Test]
        public void TargetReset_RestoresVehiclePoseWheelAndMotorState()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                var adapter = vehicle.gameObject.AddComponent<DiffDriveVehicleAdapter>();
                adapter.vehicle = vehicle;
                var target = vehicle.gameObject.AddComponent<DiffDriveSimResetTarget>();
                target.vehicle = vehicle;
                target.adapter = adapter;
                target.CaptureInitialPose();
                Assert.IsInstanceOf<SimResetTarget>(target);

                // モーターモデルに一次遅れを入れて走らせ、姿勢・車輪角・実速度が
                // 初期状態からずれた状態を作る
                vehicle.leftWheel.motorTimeConstantSec = 0.5f;
                vehicle.rightWheel.motorTimeConstantSec = 0.5f;
                adapter.SetWheelCommand(150, 150, 3.0, 3.0);
                for (int i = 0; i < 20; i++) vehicle.Advance(0.05f);
                Assert.AreNotEqual(0f, vehicle.transform.localPosition.z);
                Assert.AreNotEqual(0f, vehicle.leftWheel.AngleRad);
                Assert.AreNotEqual(0f, vehicle.leftWheel.AngularVelocityRadPerSec);
                Assert.AreEqual(150, adapter.LastTargetLeft);

                RunToEnd(target.OnReset());

                Assert.AreEqual(new Vector3(0f, 0.0335915f, 0f), vehicle.transform.localPosition);
                Assert.AreEqual(Quaternion.identity, vehicle.transform.localRotation);
                Assert.AreEqual(0f, vehicle.YawRad, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.AngleRad, Tol);
                Assert.AreEqual(0f, vehicle.rightWheel.AngleRad, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.AngularVelocityRadPerSec, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.CommandedAngularVelocityRadPerSec, Tol);
                Assert.AreEqual(0, adapter.LastTargetLeft);
                Assert.AreEqual(0, adapter.LastTargetRight);

                // 実測サンプルもリセット後の車体状態（停止・yaw 0）で取り直されている
                Assert.IsTrue(adapter.TryGetMeasuredAt(Time.fixedTimeAsDouble,
                    out double encL, out double encR, out double yawDeg, out double gz));
                Assert.AreEqual(0.0, encL);
                Assert.AreEqual(0.0, encR);
                Assert.AreEqual(0.0, yawDeg);
                Assert.AreEqual(0.0, gz);
            }
            finally
            {
                Object.DestroyImmediate(vehicle.gameObject);
            }
        }
    }
}
