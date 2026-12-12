using System;
using System.Collections.Generic;
using System.IO;
using NUnit.Framework;
using Robots.DiffDrive.Vehicle;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveProfileTests
    {
        const float Tol = 0.0001f;

        const string UnitYaml = @"
/**:
  ros__parameters:
    profile:
      robot: diffdrive
      unit: unit-test
      schema_version: 1
    vehicle:
      wheel_diameter_m: 0.08
    wheels:
      left:
        motor:
          gain: 0.9
          deadband_rad_per_s: 0.5
          time_constant_s: 0.2
";

        // ROS 側テスト（ros2_ws/src/sim2real_drivers/test/test_profile.py）と共有する
        // 突合用フィクスチャと、正規化ダンプ／ハッシュのゴールデン（設計書 §8）。
        // どちらかを変えたら両側のテストを直すこと。
        const string ReconcileUnitYaml = @"
/**:
  ros__parameters:
    profile:
      robot: diffdrive
      unit: unit-reconcile
      schema_version: 1
    vehicle:
      wheel_diameter_m: 0.08
    wheels:
      left:
        motor:
          gain: 0.9
          deadband_rad_per_s: 0.5
          time_constant_s: 0.2
    firmware:
      watchdog_s: 0.45
      encoder:
        true_slits: 18.0
    lidar:
      range_max_m: 6.5
    camera:
      image_width_px: 320
      image_height_px: 240
    sonar:
      range_max_m: 3.5
      mount:
        yaw_deg: 40.0
";

        const string SensorUnitYaml = @"
/**:
  ros__parameters:
    profile:
      robot: diffdrive
      unit: unit-sensors
      schema_version: 1
    camera:
      image_width_px: 320
      image_height_px: 240
      horizontal_fov_deg: 75.0
      publish_rate_hz: 12.0
    sonar:
      range_min_m: 0.04
      range_max_m: 3.5
      field_of_view_rad: 0.35
      range_variance_m2: 0.002
      publish_rate_hz: 8.0
      mount:
        forward_m: 0.13
        side_m: 0.07
        up_m: 0.12
        yaw_deg: 30.0
        tilt_deg: 15.0
";

        static readonly string[] ExpectedDefaultDump =
        {
            "profile.robot=diffdrive",
            "profile.unit=default",
            "profile.schema_version=1",
            "vehicle.wheel_diameter_m=0.067183",
            "vehicle.wheel_separation_m=0.12873",
            "wheels.left.motor.gain=1",
            "wheels.left.motor.deadband_rad_per_s=0",
            "wheels.left.motor.time_constant_s=0",
            "wheels.right.motor.gain=1",
            "wheels.right.motor.deadband_rad_per_s=0",
            "wheels.right.motor.time_constant_s=0",
            "firmware.target_rpm_max=50",
            "firmware.ramp_rpm_per_step=5",
            "firmware.control_period_s=0.1",
            "firmware.watchdog_s=0.3",
            "firmware.encoder.firmware_slits=24",
            "firmware.encoder.true_slits=20",
            "firmware.encoder.gear_ratio=1",
            "firmware.encoder.edges_per_slit=1",
            "lidar.beam_count=360",
            "lidar.range_min_m=0.12",
            "lidar.range_max_m=8",
            "lidar.publish_rate_hz=5",
            "camera.image_width_px=640",
            "camera.image_height_px=480",
            "camera.horizontal_fov_deg=62.2",
            "camera.publish_rate_hz=10",
            "sonar.range_min_m=0.02",
            "sonar.range_max_m=4",
            "sonar.field_of_view_rad=0.261799",
            "sonar.range_variance_m2=0.0001",
            "sonar.publish_rate_hz=10",
            "sonar.mount.forward_m=0.1",
            "sonar.mount.side_m=0.05",
            "sonar.mount.up_m=0.1",
            "sonar.mount.yaw_deg=45",
            "sonar.mount.tilt_deg=7",
        };

        static readonly string[] ExpectedUnitDump =
        {
            "profile.robot=diffdrive",
            "profile.unit=unit-reconcile",
            "profile.schema_version=1",
            "vehicle.wheel_diameter_m=0.08",
            "vehicle.wheel_separation_m=0.12873",
            "wheels.left.motor.gain=0.9",
            "wheels.left.motor.deadband_rad_per_s=0.5",
            "wheels.left.motor.time_constant_s=0.2",
            "wheels.right.motor.gain=1",
            "wheels.right.motor.deadband_rad_per_s=0",
            "wheels.right.motor.time_constant_s=0",
            "firmware.target_rpm_max=50",
            "firmware.ramp_rpm_per_step=5",
            "firmware.control_period_s=0.1",
            "firmware.watchdog_s=0.45",
            "firmware.encoder.firmware_slits=24",
            "firmware.encoder.true_slits=18",
            "firmware.encoder.gear_ratio=1",
            "firmware.encoder.edges_per_slit=1",
            "lidar.beam_count=360",
            "lidar.range_min_m=0.12",
            "lidar.range_max_m=6.5",
            "lidar.publish_rate_hz=5",
            "camera.image_width_px=320",
            "camera.image_height_px=240",
            "camera.horizontal_fov_deg=62.2",
            "camera.publish_rate_hz=10",
            "sonar.range_min_m=0.02",
            "sonar.range_max_m=3.5",
            "sonar.field_of_view_rad=0.261799",
            "sonar.range_variance_m2=0.0001",
            "sonar.publish_rate_hz=10",
            "sonar.mount.forward_m=0.1",
            "sonar.mount.side_m=0.05",
            "sonar.mount.up_m=0.1",
            "sonar.mount.yaw_deg=40",
            "sonar.mount.tilt_deg=7",
        };

        // ---------- YAML パーサ ----------

        [Test]
        public void Yaml_ParsesNestedMapsScalarsAndComments()
        {
            var root = DiffDriveProfileYaml.Parse(
                "# 先頭コメント\n" +
                "/**:\n" +
                "  ros__parameters:\n" +
                "    vehicle:\n" +
                "      wheel_diameter_m: 0.0672 # 実測\n" +
                "      wheel_separation_m: 0.1287\n");

            var parameters = ParametersOf(root);
            var vehicle = (Dictionary<string, object>)parameters["vehicle"];
            Assert.AreEqual("0.0672", vehicle["wheel_diameter_m"]);
            Assert.AreEqual("0.1287", vehicle["wheel_separation_m"]);
        }

        [Test]
        public void Yaml_RejectsDuplicateKey()
        {
            Assert.Throws<FormatException>(() => DiffDriveProfileYaml.Parse("a:\n  b: 1\n  b: 2\n"));
        }

        [Test]
        public void Yaml_RejectsChildUnderScalar()
        {
            Assert.Throws<FormatException>(() => DiffDriveProfileYaml.Parse("a: 1\n  b: 2\n"));
        }

        [Test]
        public void Yaml_RejectsInconsistentIndentation()
        {
            Assert.Throws<FormatException>(() => DiffDriveProfileYaml.Parse("a:\n  b: 1\n   c: 2\n"));
        }

        // ---------- 層の解決 ----------

        [Test]
        public void Resolver_NoFiles_CodeDefaults()
        {
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, null, out var resolved, out string error), error);
            var defaults = DiffDriveVehicleDimensions.UrdfDefaults;
            Assert.AreEqual("diffdrive", resolved.Robot);
            Assert.AreEqual("default", resolved.Unit);
            Assert.AreEqual(1, resolved.SchemaVersion);
            Assert.AreEqual(defaults.wheelDiameter, resolved.WheelDiameterM, Tol);
            Assert.AreEqual(defaults.wheelSeparation, resolved.WheelSeparationM, Tol);
            AssertMotorIdeal(resolved.LeftMotor);
            AssertMotorIdeal(resolved.RightMotor);
            Assert.IsEmpty(resolved.Warnings);
        }

        [Test]
        public void Resolver_TypeDefaultFile_MatchesCodeDefaults()
        {
            // リポジトリに置いた型式既定そのものが、コード既定と同値に解決されること
            // （プロファイル経路でも従来動作が変わらないことの担保）。
            string path = DiffDriveProfileLoader.FindProfileFile(DiffDriveProfileLoader.DefaultTypeDefaultPath);
            Assert.IsNotNull(path, "型式既定ファイルが見つかりません");
            Assert.IsTrue(DiffDriveProfileFile.TryLoad(path, out var root, out string loadError), loadError);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(root, null, out var resolved, out string error), error);

            var defaults = DiffDriveVehicleDimensions.UrdfDefaults;
            Assert.AreEqual("default", resolved.Unit);
            Assert.AreEqual(defaults.wheelDiameter, resolved.WheelDiameterM, Tol);
            Assert.AreEqual(defaults.wheelSeparation, resolved.WheelSeparationM, Tol);
            AssertMotorIdeal(resolved.LeftMotor);
            AssertMotorIdeal(resolved.RightMotor);
            AssertFirmwareDefaults(resolved.Firmware);
            AssertLidarDefaults(resolved.Lidar);
            Assert.IsEmpty(resolved.Warnings);
        }

        [Test]
        public void Resolver_UnitOverridesOnlySpecifiedKeys()
        {
            var unit = DiffDriveProfileYaml.Parse(UnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);

            Assert.AreEqual("unit-test", resolved.Unit);
            Assert.AreEqual(0.08f, resolved.WheelDiameterM, Tol);
            // 書いていない量は下の層（コード既定）のまま
            Assert.AreEqual(0.12873f, resolved.WheelSeparationM, Tol);
            Assert.AreEqual(0.9f, resolved.LeftMotor.Gain, Tol);
            Assert.AreEqual(0.5f, resolved.LeftMotor.DeadbandRadPerSec, Tol);
            Assert.AreEqual(0.2f, resolved.LeftMotor.TimeConstantSec, Tol);
            AssertMotorIdeal(resolved.RightMotor);
        }

        [Test]
        public void Resolver_UnitWinsOverTypeDefault()
        {
            string typePath = DiffDriveProfileLoader.FindProfileFile(DiffDriveProfileLoader.DefaultTypeDefaultPath);
            Assert.IsTrue(DiffDriveProfileFile.TryLoad(typePath, out var typeRoot, out string loadError), loadError);
            var unit = DiffDriveProfileYaml.Parse(UnitYaml);

            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(typeRoot, unit, out var resolved, out string error), error);
            Assert.AreEqual("unit-test", resolved.Unit);
            Assert.AreEqual(0.08f, resolved.WheelDiameterM, Tol);
            Assert.AreEqual(0.9f, resolved.LeftMotor.Gain, Tol);
        }

        [Test]
        public void Resolver_RejectsRobotMismatch()
        {
            var unit = DiffDriveProfileYaml.Parse(UnitYaml.Replace("robot: diffdrive", "robot: so101"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("profile.robot", error);
        }

        [Test]
        public void Resolver_RejectsUnsupportedSchemaVersion()
        {
            var unit = DiffDriveProfileYaml.Parse(UnitYaml.Replace("schema_version: 1", "schema_version: 2"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("schema_version", error);
        }

        [Test]
        public void Resolver_RejectsMissingProfileSection()
        {
            var unit = DiffDriveProfileYaml.Parse("/**:\n  ros__parameters:\n    vehicle:\n      wheel_diameter_m: 0.08\n");
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("profile", error);
        }

        [Test]
        public void Resolver_RejectsNegativeDeadband()
        {
            var unit = DiffDriveProfileYaml.Parse(UnitYaml.Replace("deadband_rad_per_s: 0.5", "deadband_rad_per_s: -0.5"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("deadband_rad_per_s", error);
        }

        [Test]
        public void Resolver_RejectsNonFiniteValue()
        {
            var unit = DiffDriveProfileYaml.Parse(UnitYaml.Replace("wheel_diameter_m: 0.08", "wheel_diameter_m: NaN"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("wheel_diameter_m", error);
        }

        [Test]
        public void Resolver_UnknownKeyWarnsButResolves()
        {
            var unit = DiffDriveProfileYaml.Parse(UnitYaml.Replace(
                "      wheel_diameter_m: 0.08\n",
                "      wheel_diameter_m: 0.08\n      unknown_thing_m: 3\n"));
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);
            Assert.AreEqual(1, resolved.Warnings.Count);
            StringAssert.Contains("unknown_thing_m", resolved.Warnings[0]);
        }

        [Test]
        public void ResolvedProfile_HashChangesWithValues()
        {
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, null, out var defaults, out _));
            var unit = DiffDriveProfileYaml.Parse(UnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var changed, out _));
            Assert.AreNotEqual(defaults.ComputeHash(), changed.ComputeHash());
            Assert.AreEqual(12, defaults.ComputeHash().Length);
        }

        // ---------- firmware / lidar の解決 ----------

        [Test]
        public void Resolver_NoFiles_FirmwareAndLidarDefaults()
        {
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, null, out var resolved, out string error), error);
            AssertFirmwareDefaults(resolved.Firmware);
            AssertLidarDefaults(resolved.Lidar);
        }

        [Test]
        public void Resolver_UnitOverridesFirmwareAndLidar()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);

            Assert.AreEqual(0.45f, resolved.Firmware.WatchdogS, Tol);
            Assert.AreEqual(18f, resolved.Firmware.EncoderTrueSlits, Tol);
            // 書いていない firmware 量は下の層（コード既定）のまま
            Assert.AreEqual(50f, resolved.Firmware.TargetRpmMax, Tol);
            Assert.AreEqual(24f, resolved.Firmware.EncoderFirmwareSlits, Tol);
            Assert.AreEqual(6.5f, resolved.Lidar.RangeMaxM, Tol);
            // 書いていない lidar 量は下の層のまま
            Assert.AreEqual(360, resolved.Lidar.BeamCount);
            Assert.AreEqual(0.12f, resolved.Lidar.RangeMinM, Tol);
            Assert.AreEqual(5f, resolved.Lidar.PublishRateHz, Tol);
        }

        [Test]
        public void Resolver_RejectsNegativeWatchdog()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml.Replace("watchdog_s: 0.45", "watchdog_s: -0.1"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("watchdog_s", error);
        }

        [Test]
        public void Resolver_RejectsTooFewBeams()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml.Replace("range_max_m: 6.5", "beam_count: 2"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("lidar", error);
        }

        [Test]
        public void Resolver_RejectsNonIntegralBeamCount()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml.Replace("range_max_m: 6.5", "beam_count: 360.5"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("beam_count", error);
        }

        [Test]
        public void Resolver_RejectsCameraFovOf180Deg()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml.Replace("image_width_px: 320", "horizontal_fov_deg: 180"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("camera", error);
        }

        [Test]
        public void Resolver_RejectsSonarRangeMaxNotAboveMin()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml.Replace("range_max_m: 3.5", "range_max_m: 0.02"));
            Assert.IsFalse(DiffDriveProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("sonar", error);
        }

        // ---------- 解決の一致（§8、ROS 側と共有するゴールデン） ----------

        [Test]
        public void Reconcile_TypeDefaultDumpMatchesGolden()
        {
            string typePath = DiffDriveProfileLoader.FindProfileFile(DiffDriveProfileLoader.DefaultTypeDefaultPath);
            Assert.IsNotNull(typePath, "型式既定ファイルが見つかりません");
            Assert.IsTrue(DiffDriveProfileFile.TryLoad(typePath, out var typeRoot, out string loadError), loadError);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(typeRoot, null, out var resolved, out string error), error);

            Assert.AreEqual(string.Join("\n", ExpectedDefaultDump), resolved.CanonicalDump());
            Assert.AreEqual("675aeae4b209", resolved.ComputeHash());
        }

        [Test]
        public void Reconcile_UnitDumpMatchesGolden()
        {
            string typePath = DiffDriveProfileLoader.FindProfileFile(DiffDriveProfileLoader.DefaultTypeDefaultPath);
            Assert.IsTrue(DiffDriveProfileFile.TryLoad(typePath, out var typeRoot, out string loadError), loadError);
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(typeRoot, unit, out var resolved, out string error), error);

            Assert.AreEqual(string.Join("\n", ExpectedUnitDump), resolved.CanonicalDump());
            Assert.AreEqual("26ccc649abae", resolved.ComputeHash());
        }

        // ---------- 車体への適用 ----------

        [Test]
        public void Loader_ApplyResolved_ChangesMotorGeometryAndPositions()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                var loader = vehicle.gameObject.AddComponent<DiffDriveProfileLoader>();
                var unit = DiffDriveProfileYaml.Parse(UnitYaml);
                Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);

                loader.ApplyResolved(vehicle, resolved);

                Assert.AreEqual(0.08f, vehicle.dimensions.wheelDiameter, Tol);
                Assert.AreEqual(0.12873f, vehicle.dimensions.wheelSeparation, Tol);
                Assert.AreEqual(0.04f, vehicle.leftWheel.wheelRadius, Tol);
                Assert.AreEqual(0.04f, vehicle.rightWheel.wheelRadius, Tol);
                Assert.AreEqual(0.9f, vehicle.leftWheel.motorGain, Tol);
                Assert.AreEqual(0.5f, vehicle.leftWheel.motorDeadbandRadPerSec, Tol);
                Assert.AreEqual(0.2f, vehicle.leftWheel.motorTimeConstantSec, Tol);
                Assert.AreEqual(1f, vehicle.rightWheel.motorGain, Tol);
                // モーターモデルへも反映される（SyncMotorModel 経由）
                Assert.AreEqual(0.9f, vehicle.leftWheel.MotorModel.Gain, Tol);
                // 車輪位置とルート高さが寸法に追随する
                Assert.AreEqual(vehicle.dimensions.LeftWheelPosition, vehicle.leftWheel.transform.localPosition);
                Assert.AreEqual(0.04f, vehicle.transform.localPosition.y, Tol);
                // 適用後の車体が既存の検証を通る
                Assert.IsTrue(DiffDriveVehicleChecks.TryValidate(vehicle, out string checkError), checkError);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Loader_DefaultResolution_LeavesBuiltVehicleUnchanged()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                var loader = vehicle.gameObject.AddComponent<DiffDriveProfileLoader>();
                Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, null, out var resolved, out string error), error);

                loader.ApplyResolved(vehicle, resolved);

                var defaults = DiffDriveVehicleDimensions.UrdfDefaults;
                Assert.AreEqual(defaults.wheelDiameter, vehicle.dimensions.wheelDiameter, Tol);
                Assert.AreEqual(defaults.wheelSeparation, vehicle.dimensions.wheelSeparation, Tol);
                Assert.AreEqual(defaults.WheelRadius, vehicle.leftWheel.wheelRadius, Tol);
                Assert.AreEqual(1f, vehicle.leftWheel.motorGain, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.motorDeadbandRadPerSec, Tol);
                Assert.AreEqual(0f, vehicle.leftWheel.motorTimeConstantSec, Tol);
                Assert.IsTrue(vehicle.leftWheel.MotorModel.IsIdeal);
                Assert.AreEqual(defaults.LeftWheelPosition, vehicle.leftWheel.transform.localPosition);
                Assert.AreEqual(defaults.WheelRadius, vehicle.transform.localPosition.y, Tol);
                Assert.IsTrue(DiffDriveVehicleChecks.TryValidate(vehicle, out string checkError), checkError);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Loader_TryLoadAndApply_WithUnitFile_AppliesUnitValues()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            string tempPath = Path.Combine(Path.GetTempPath(), "diffdrive-unit-test-" + Guid.NewGuid().ToString("N") + ".yaml");
            try
            {
                File.WriteAllText(tempPath, UnitYaml);
                var loader = vehicle.gameObject.AddComponent<DiffDriveProfileLoader>();
                Assert.IsTrue(loader.TryLoadAndApply(vehicle, tempPath, out string error), error);
                Assert.IsNotNull(loader.Resolved);
                Assert.AreEqual("unit-test", loader.Resolved.Unit);
                Assert.AreEqual(0.9f, vehicle.leftWheel.motorGain, Tol);
                Assert.AreEqual(0.08f, vehicle.dimensions.wheelDiameter, Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
                if (File.Exists(tempPath)) File.Delete(tempPath);
            }
        }

        [Test]
        public void Loader_TryLoadAndApply_MissingUnitFile_Fails()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                var loader = vehicle.gameObject.AddComponent<DiffDriveProfileLoader>();
                string missing = Path.Combine(Path.GetTempPath(), "diffdrive-no-such-unit.yaml");
                Assert.IsFalse(loader.TryLoadAndApply(vehicle, missing, out string error));
                StringAssert.Contains("見つかりません", error);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        // ---------- 周辺コンポーネントへの適用（段階2） ----------

        [Test]
        public void Loader_ApplyToVirtualPico_SetsGeometryAndFirmware()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);
            var go = new GameObject("pico-test");
            go.SetActive(false);   // Awake（コア生成）を走らせない
            var loaderGo = new GameObject("loader-test");
            loaderGo.SetActive(false);
            try
            {
                var pico = go.AddComponent<VirtualPicoBehaviour>();
                var loader = loaderGo.AddComponent<DiffDriveProfileLoader>();

                loader.ApplyToVirtualPico(pico, resolved);

                Assert.AreEqual(0.04, pico.WheelRadius, 1e-6);
                Assert.AreEqual(0.12873, pico.WheelSeparation, 1e-6);
                Assert.AreEqual(0.45, pico.WatchdogSec, 1e-6);
                Assert.AreEqual(18.0, pico.TrueEncoderSlits, 1e-6);
                // 書いていない量は既定のまま
                Assert.AreEqual(50.0, pico.TargetRpmMaxFw, 1e-6);
                Assert.AreEqual(5.0, pico.RampRpmPerStep, 1e-6);
                Assert.AreEqual(0.1, pico.CtrlPeriod, 1e-6);
                Assert.AreEqual(24.0, pico.FirmwareEncoderSlits, 1e-6);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
                UnityEngine.Object.DestroyImmediate(loaderGo);
            }
        }

        [Test]
        public void Loader_ApplyToLidar_SetsFields()
        {
            var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);
            var go = new GameObject("lidar-test");
            go.SetActive(false);
            var loaderGo = new GameObject("loader-test");
            loaderGo.SetActive(false);
            try
            {
                var lidar = go.AddComponent<DiffDriveLidarPublisher>();
                var loader = loaderGo.AddComponent<DiffDriveProfileLoader>();

                loader.ApplyToLidar(lidar, resolved);

                Assert.AreEqual(360, lidar.beamCount);
                Assert.AreEqual(0.12f, lidar.rangeMin, Tol);
                Assert.AreEqual(6.5f, lidar.rangeMax, Tol);
                Assert.AreEqual(5f, lidar.publishRateHz, Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
                UnityEngine.Object.DestroyImmediate(loaderGo);
            }
        }

        [Test]
        public void Loader_ApplyToCamera_SetsFields()
        {
            var unit = DiffDriveProfileYaml.Parse(SensorUnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);
            var go = new GameObject("camera-test");
            go.SetActive(false);
            try
            {
                var camera = go.AddComponent<DiffDriveCameraPublisher>();
                var loader = go.AddComponent<DiffDriveProfileLoader>();

                loader.ApplyToCamera(camera, resolved);

                Assert.AreEqual(320, camera.imageWidth);
                Assert.AreEqual(240, camera.imageHeight);
                Assert.AreEqual(75f, camera.horizontalFovDeg, Tol);
                Assert.AreEqual(12f, camera.publishRateHz, Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
            }
        }

        [TestCase(-1)]
        [TestCase(0)]
        public void Loader_ApplyToSonar_SetsFieldsAndMount(int side)
        {
            var unit = DiffDriveProfileYaml.Parse(SensorUnitYaml);
            Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);
            var go = new GameObject("sonar-test");
            go.SetActive(false);
            try
            {
                var sonar = AddSonarWithDefaultMount(go.transform, "sonar_frame", side);
                var loader = go.AddComponent<DiffDriveProfileLoader>();
                sonar.rayCount = 7;

                loader.ApplyToSonar(sonar, resolved);

                Assert.AreEqual(0.04f, sonar.rangeMin, Tol);
                Assert.AreEqual(3.5f, sonar.rangeMax, Tol);
                Assert.AreEqual(0.35f, sonar.fieldOfViewRad, Tol);
                Assert.AreEqual(0.002f, sonar.rangeVariance, Tol);
                Assert.AreEqual(8f, sonar.publishRateHz, Tol);
                Assert.AreEqual(7, sonar.rayCount);
                var expectedPosition = new Vector3(side * 0.07f, 0.12f, 0.13f);
                var expectedForward = Quaternion.Euler(-15f, side * 30f, 0f) * Vector3.forward;
                Assert.Less(Vector3.Distance(expectedPosition, sonar.transform.localPosition), Tol);
                Assert.Less(Vector3.Distance(expectedForward, sonar.transform.localRotation * Vector3.forward), Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void Loader_ApplyPeripherals_OnBuiltVehicle()
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            try
            {
                vehicle.gameObject.SetActive(false);   // 追加コンポーネントの Awake を走らせない
                var pico = vehicle.gameObject.AddComponent<VirtualPicoBehaviour>();
                var lidar = vehicle.laserFrame.gameObject.AddComponent<DiffDriveLidarPublisher>();
                var loader = vehicle.gameObject.AddComponent<DiffDriveProfileLoader>();
                var cameraFrame = new GameObject("camera_frame");
                cameraFrame.transform.SetParent(vehicle.transform, false);
                var camera = cameraFrame.AddComponent<DiffDriveCameraPublisher>();
                var sonars = new[]
                {
                    AddSonarWithDefaultMount(vehicle.transform, "sonar_front_left_link", -1),
                    AddSonarWithDefaultMount(vehicle.transform, "sonar_front_link", 0),
                    AddSonarWithDefaultMount(vehicle.transform, "sonar_front_right_link", 1),
                };
                var unit = DiffDriveProfileYaml.Parse(ReconcileUnitYaml);
                Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);

                string summary = loader.ApplyPeripherals(vehicle, resolved);

                StringAssert.Contains("pico", summary);
                StringAssert.Contains("lidar", summary);
                StringAssert.Contains("camera 320x240 fov=62.2 rate=10", summary);
                StringAssert.Contains("sonar x3 range=(0.02,3.5) rate=10", summary);
                Assert.AreEqual(0.04, pico.WheelRadius, 1e-6);
                Assert.AreEqual(0.45, pico.WatchdogSec, 1e-6);
                Assert.AreEqual(6.5f, lidar.rangeMax, Tol);
                Assert.AreEqual(320, camera.imageWidth);
                Assert.AreEqual(240, camera.imageHeight);
                foreach (var sonar in sonars)
                    Assert.AreEqual(3.5f, sonar.rangeMax, Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(vehicle.gameObject);
            }
        }

        [Test]
        public void Loader_PeripheralsWithDefaults_LeaveValuesUnchanged()
        {
            var go = new GameObject("pico-default-test");
            go.SetActive(false);
            var lidarGo = new GameObject("lidar-default-test");
            lidarGo.SetActive(false);
            var loaderGo = new GameObject("loader-test");
            loaderGo.SetActive(false);
            try
            {
                var pico = go.AddComponent<VirtualPicoBehaviour>();
                var lidar = lidarGo.AddComponent<DiffDriveLidarPublisher>();
                var cameraFrame = new GameObject("camera_frame");
                cameraFrame.transform.SetParent(go.transform, false);
                cameraFrame.transform.localPosition = new Vector3(
                    0f, DiffDriveCameraMath.DefaultMountUpM, DiffDriveCameraMath.DefaultMountForwardM);
                var camera = cameraFrame.AddComponent<DiffDriveCameraPublisher>();
                var cameraPosition = cameraFrame.transform.localPosition;
                var cameraRotation = cameraFrame.transform.localRotation;
                var loader = loaderGo.AddComponent<DiffDriveProfileLoader>();
                Assert.IsTrue(DiffDriveProfileResolver.TryResolve(null, null, out var resolved, out string error), error);

                loader.ApplyToVirtualPico(pico, resolved);
                loader.ApplyToLidar(lidar, resolved);
                loader.ApplyToCamera(camera, resolved);

                // 既定の解決では、シーン生成時の値（= コード既定）と一致したまま
                Assert.AreEqual(0.0335915, pico.WheelRadius, 1e-6);
                Assert.AreEqual(0.12873, pico.WheelSeparation, 1e-6);
                Assert.AreEqual(0.3, pico.WatchdogSec, 1e-6);
                Assert.AreEqual(360, lidar.beamCount);
                Assert.AreEqual(0.12f, lidar.rangeMin, Tol);
                Assert.AreEqual(8f, lidar.rangeMax, Tol);
                Assert.AreEqual(5f, lidar.publishRateHz, Tol);
                Assert.AreEqual(DiffDriveCameraMath.DefaultWidth, camera.imageWidth);
                Assert.AreEqual(DiffDriveCameraMath.DefaultHeight, camera.imageHeight);
                Assert.AreEqual(DiffDriveCameraMath.DefaultHorizontalFovDeg, camera.horizontalFovDeg, Tol);
                Assert.AreEqual(DiffDriveCameraMath.DefaultPublishRateHz, camera.publishRateHz, Tol);
                Assert.AreEqual(cameraPosition, cameraFrame.transform.localPosition);
                Assert.AreEqual(cameraRotation, cameraFrame.transform.localRotation);

                for (int side = -1; side <= 1; side++)
                {
                    var sonar = AddSonarWithDefaultMount(go.transform, "sonar_frame", side);
                    var position = sonar.transform.localPosition;
                    var rotation = sonar.transform.localRotation;

                    loader.ApplyToSonar(sonar, resolved);

                    Assert.AreEqual(DiffDriveSonarMath.DefaultRangeMin, sonar.rangeMin, Tol);
                    Assert.AreEqual(DiffDriveSonarMath.DefaultRangeMax, sonar.rangeMax, Tol);
                    Assert.AreEqual(DiffDriveSonarMath.DefaultFieldOfViewRad, sonar.fieldOfViewRad, Tol);
                    Assert.AreEqual(DiffDriveSonarMath.DefaultRangeVariance, sonar.rangeVariance, Tol);
                    Assert.AreEqual(DiffDriveSonarMath.DefaultPublishRateHz, sonar.publishRateHz, Tol);
                    Assert.AreEqual(position, sonar.transform.localPosition);
                    Assert.AreEqual(rotation, sonar.transform.localRotation);
                }
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
                UnityEngine.Object.DestroyImmediate(lidarGo);
                UnityEngine.Object.DestroyImmediate(loaderGo);
            }
        }

        // ---------- 補助 ----------

        static DiffDriveSonarPublisher AddSonarWithDefaultMount(Transform parent, string name, int side)
        {
            var frame = new GameObject(name);
            frame.transform.SetParent(parent, false);
            frame.transform.localPosition = new Vector3(side * DiffDriveSonarMath.DefaultMountSideM,
                DiffDriveSonarMath.DefaultMountUpM, DiffDriveSonarMath.DefaultMountForwardM);
            frame.transform.localRotation = Quaternion.Euler(
                -DiffDriveSonarMath.DefaultMountTiltDeg, side * DiffDriveSonarMath.DefaultMountYawDeg, 0f);
            return frame.AddComponent<DiffDriveSonarPublisher>();
        }

        static Dictionary<string, object> ParametersOf(Dictionary<string, object> root)
        {
            var node = (Dictionary<string, object>)root["/**"];
            return (Dictionary<string, object>)node["ros__parameters"];
        }

        static void AssertMotorIdeal(DiffDriveMotorParameters motor)
        {
            Assert.AreEqual(1f, motor.Gain, Tol);
            Assert.AreEqual(0f, motor.DeadbandRadPerSec, Tol);
            Assert.AreEqual(0f, motor.TimeConstantSec, Tol);
        }

        static void AssertFirmwareDefaults(DiffDriveFirmwareParameters firmware)
        {
            var defaults = DiffDriveFirmwareParameters.Defaults;
            Assert.AreEqual(defaults.TargetRpmMax, firmware.TargetRpmMax, Tol);
            Assert.AreEqual(defaults.RampRpmPerStep, firmware.RampRpmPerStep, Tol);
            Assert.AreEqual(defaults.ControlPeriodS, firmware.ControlPeriodS, Tol);
            Assert.AreEqual(defaults.WatchdogS, firmware.WatchdogS, Tol);
            Assert.AreEqual(defaults.EncoderFirmwareSlits, firmware.EncoderFirmwareSlits, Tol);
            Assert.AreEqual(defaults.EncoderTrueSlits, firmware.EncoderTrueSlits, Tol);
            Assert.AreEqual(defaults.EncoderGearRatio, firmware.EncoderGearRatio, Tol);
            Assert.AreEqual(defaults.EncoderEdgesPerSlit, firmware.EncoderEdgesPerSlit, Tol);
        }

        static void AssertLidarDefaults(DiffDriveLidarParameters lidar)
        {
            var defaults = DiffDriveLidarParameters.Defaults;
            Assert.AreEqual(defaults.BeamCount, lidar.BeamCount);
            Assert.AreEqual(defaults.RangeMinM, lidar.RangeMinM, Tol);
            Assert.AreEqual(defaults.RangeMaxM, lidar.RangeMaxM, Tol);
            Assert.AreEqual(defaults.PublishRateHz, lidar.PublishRateHz, Tol);
        }
    }
}
