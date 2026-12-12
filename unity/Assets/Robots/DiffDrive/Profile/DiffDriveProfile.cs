// 個体プロファイル（docs/sim2real/parameter_profiles.md）の解決と読み込み。
// 層は コード既定値 < 型式既定ファイル < 個体プロファイル の順で重ね（後が勝つ）、
// DiffDrive の Unity 側が使う有効値を確定する。
// 解決の対象は車体幾何（wheel_diameter_m / wheel_separation_m）、左右のモーター
// モデル、firmware 節（仮想 Pico の車輪モデルとエンコーダ）、lidar 節、camera 節、
// sonar 節。
// ROS 側（sim2real_drivers/profile.py）と同じ入力からは同じ有効値・同じ
// 正規化ダンプ・同じハッシュが得られる（設計書 §8）。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using Robots.DiffDrive.Vehicle;

namespace Robots.DiffDrive
{
    /// <summary>1車輪ぶんのモーターモデルパラメータ（プロファイル解決後の値）。</summary>
    public struct DiffDriveMotorParameters
    {
        public float Gain;
        public float DeadbandRadPerSec;
        public float TimeConstantSec;

        /// <summary>コード既定値。指令がそのまま実際の角速度になる理想モデル。</summary>
        public static DiffDriveMotorParameters Ideal => new DiffDriveMotorParameters
        {
            Gain = 1f,
            DeadbandRadPerSec = 0f,
            TimeConstantSec = 0f,
        };

        public bool TryValidate(string label, out string error)
        {
            if (!IsFinite(Gain) || Gain <= 0f) { error = label + "の gain が正の有限値ではありません"; return false; }
            if (!IsFinite(DeadbandRadPerSec) || DeadbandRadPerSec < 0f) { error = label + "の deadband_rad_per_s が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(TimeConstantSec) || TimeConstantSec < 0f) { error = label + "の time_constant_s が 0 以上の有限値ではありません"; return false; }
            error = null;
            return true;
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }
    }

    /// <summary>ファームウェア節のパラメータ（仮想 Pico の車輪モデルとエンコーダ）。</summary>
    public struct DiffDriveFirmwareParameters
    {
        public float TargetRpmMax;
        public float RampRpmPerStep;
        public float ControlPeriodS;
        public float WatchdogS;
        public float EncoderFirmwareSlits;
        public float EncoderTrueSlits;
        public float EncoderGearRatio;
        public float EncoderEdgesPerSlit;

        /// <summary>コード既定値。VirtualPicoWheelModel のコンストラクタ既定と同値。</summary>
        public static DiffDriveFirmwareParameters Defaults => new DiffDriveFirmwareParameters
        {
            TargetRpmMax = 50f,
            RampRpmPerStep = 5f,
            ControlPeriodS = 0.1f,
            WatchdogS = 0.3f,
            EncoderFirmwareSlits = 24f,
            EncoderTrueSlits = 20f,
            EncoderGearRatio = 1f,
            EncoderEdgesPerSlit = 1f,
        };

        public bool TryValidate(out string error)
        {
            if (!IsFinite(TargetRpmMax) || TargetRpmMax <= 0f) { error = "firmware.target_rpm_max が正の有限値ではありません"; return false; }
            if (!IsFinite(RampRpmPerStep) || RampRpmPerStep < 0f) { error = "firmware.ramp_rpm_per_step が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(ControlPeriodS) || ControlPeriodS <= 0f) { error = "firmware.control_period_s が正の有限値ではありません"; return false; }
            if (!IsFinite(WatchdogS) || WatchdogS < 0f) { error = "firmware.watchdog_s が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(EncoderFirmwareSlits) || EncoderFirmwareSlits <= 0f) { error = "firmware.encoder.firmware_slits が正の有限値ではありません"; return false; }
            if (!IsFinite(EncoderTrueSlits) || EncoderTrueSlits <= 0f) { error = "firmware.encoder.true_slits が正の有限値ではありません"; return false; }
            if (!IsFinite(EncoderGearRatio) || EncoderGearRatio <= 0f) { error = "firmware.encoder.gear_ratio が正の有限値ではありません"; return false; }
            if (!IsFinite(EncoderEdgesPerSlit) || EncoderEdgesPerSlit <= 0f) { error = "firmware.encoder.edges_per_slit が正の有限値ではありません"; return false; }
            error = null;
            return true;
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }
    }

    /// <summary>lidar 節のパラメータ（DiffDriveLidarPublisher の設定）。</summary>
    public struct DiffDriveLidarParameters
    {
        public int BeamCount;
        public float RangeMinM;
        public float RangeMaxM;
        public float PublishRateHz;

        /// <summary>コード既定値。DiffDriveLidarMath の既定と同値。</summary>
        public static DiffDriveLidarParameters Defaults => new DiffDriveLidarParameters
        {
            BeamCount = DiffDriveLidarMath.DefaultBeamCount,
            RangeMinM = DiffDriveLidarMath.DefaultRangeMin,
            RangeMaxM = DiffDriveLidarMath.DefaultRangeMax,
            PublishRateHz = DiffDriveLidarMath.DefaultPublishRateHz,
        };

        public bool TryValidate(out string error)
        {
            // 検証条件は既存の DiffDriveLidarMath.IsValidConfiguration をそのまま使う。
            if (!DiffDriveLidarMath.IsValidConfiguration(BeamCount, RangeMinM, RangeMaxM, PublishRateHz))
            { error = "lidar の設定が不正です（beam_count は 3 以上、0 <= range_min_m < range_max_m、publish_rate_hz は正の有限値）"; return false; }
            error = null;
            return true;
        }
    }

    /// <summary>camera 節のパラメータ（DiffDriveCameraPublisher の設定）。</summary>
    public struct DiffDriveCameraParameters
    {
        public int ImageWidthPx;
        public int ImageHeightPx;
        public float HorizontalFovDeg;
        public float PublishRateHz;

        /// <summary>コード既定値。DiffDriveCameraMath の既定と同値。</summary>
        public static DiffDriveCameraParameters Defaults => new DiffDriveCameraParameters
        {
            ImageWidthPx = DiffDriveCameraMath.DefaultWidth,
            ImageHeightPx = DiffDriveCameraMath.DefaultHeight,
            HorizontalFovDeg = DiffDriveCameraMath.DefaultHorizontalFovDeg,
            PublishRateHz = DiffDriveCameraMath.DefaultPublishRateHz,
        };

        public bool TryValidate(out string error)
        {
            // 検証条件は既存の DiffDriveCameraMath.IsValidConfiguration を使う。
            // schema に無い量（ノイズ・明るさ）には、常に条件を満たす値を渡す。
            if (!DiffDriveCameraMath.IsValidConfiguration(
                    ImageWidthPx, ImageHeightPx, HorizontalFovDeg, PublishRateHz, 0f, 1f))
            { error = "camera の設定が不正です（image_width_px と image_height_px は正の整数、0 < horizontal_fov_deg < 180、publish_rate_hz は正の有限値）"; return false; }
            error = null;
            return true;
        }
    }

    /// <summary>sonar 節のパラメータ（DiffDriveSonarPublisher の設定と取り付け条件）。</summary>
    public struct DiffDriveSonarParameters
    {
        public float RangeMinM;
        public float RangeMaxM;
        public float FieldOfViewRad;
        public float RangeVarianceM2;
        public float PublishRateHz;
        public float MountForwardM;
        public float MountSideM;
        public float MountUpM;
        public float MountYawDeg;
        public float MountTiltDeg;

        /// <summary>コード既定値。DiffDriveSonarMath の既定と同値。</summary>
        public static DiffDriveSonarParameters Defaults => new DiffDriveSonarParameters
        {
            RangeMinM = DiffDriveSonarMath.DefaultRangeMin,
            RangeMaxM = DiffDriveSonarMath.DefaultRangeMax,
            FieldOfViewRad = DiffDriveSonarMath.DefaultFieldOfViewRad,
            RangeVarianceM2 = DiffDriveSonarMath.DefaultRangeVariance,
            PublishRateHz = DiffDriveSonarMath.DefaultPublishRateHz,
            MountForwardM = DiffDriveSonarMath.DefaultMountForwardM,
            MountSideM = DiffDriveSonarMath.DefaultMountSideM,
            MountUpM = DiffDriveSonarMath.DefaultMountUpM,
            MountYawDeg = DiffDriveSonarMath.DefaultMountYawDeg,
            MountTiltDeg = DiffDriveSonarMath.DefaultMountTiltDeg,
        };

        public bool TryValidate(out string error)
        {
            // 検証条件は既存の DiffDriveSonarMath.IsValidConfiguration を使う。
            // schema に無い ray_count には既定値を渡す。
            if (!DiffDriveSonarMath.IsValidConfiguration(
                    RangeMinM, RangeMaxM, FieldOfViewRad, DiffDriveSonarMath.DefaultRayCount,
                    PublishRateHz, RangeVarianceM2))
            { error = "sonar の設定が不正です（0 <= range_min_m < range_max_m、0 < field_of_view_rad < π、range_variance_m2 は 0 以上、publish_rate_hz は正の有限値）"; return false; }
            if (!IsFinite(MountForwardM) || !IsFinite(MountSideM) || !IsFinite(MountUpM) ||
                !IsFinite(MountYawDeg) || !IsFinite(MountTiltDeg))
            { error = "sonar.mount の値が有限値ではありません"; return false; }
            error = null;
            return true;
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }
    }

    /// <summary>層を解決した後の有効値一式。</summary>
    public sealed class DiffDriveResolvedProfile
    {
        public string Robot { get; internal set; }
        public string Unit { get; internal set; }
        public int SchemaVersion { get; internal set; }
        public float WheelDiameterM { get; internal set; }
        public float WheelSeparationM { get; internal set; }
        public DiffDriveMotorParameters LeftMotor { get; internal set; }
        public DiffDriveMotorParameters RightMotor { get; internal set; }
        public DiffDriveFirmwareParameters Firmware { get; internal set; }
        public DiffDriveLidarParameters Lidar { get; internal set; }
        public DiffDriveCameraParameters Camera { get; internal set; }
        public DiffDriveSonarParameters Sonar { get; internal set; }
        public IReadOnlyList<string> Warnings { get; internal set; } = new List<string>();

        /// <summary>解決済み有効値の正規化ダンプ（key=value を schema の並び順で改行連結）。
        /// ROS 側（sim2real_drivers/profile.py の canonical_dump）と一致させる。</summary>
        public string CanonicalDump()
        {
            return string.Join("\n", new[]
            {
                "profile.robot=" + Robot,
                "profile.unit=" + Unit,
                "profile.schema_version=" + SchemaVersion.ToString(CultureInfo.InvariantCulture),
                "vehicle.wheel_diameter_m=" + Format(WheelDiameterM),
                "vehicle.wheel_separation_m=" + Format(WheelSeparationM),
                "wheels.left.motor.gain=" + Format(LeftMotor.Gain),
                "wheels.left.motor.deadband_rad_per_s=" + Format(LeftMotor.DeadbandRadPerSec),
                "wheels.left.motor.time_constant_s=" + Format(LeftMotor.TimeConstantSec),
                "wheels.right.motor.gain=" + Format(RightMotor.Gain),
                "wheels.right.motor.deadband_rad_per_s=" + Format(RightMotor.DeadbandRadPerSec),
                "wheels.right.motor.time_constant_s=" + Format(RightMotor.TimeConstantSec),
                "firmware.target_rpm_max=" + Format(Firmware.TargetRpmMax),
                "firmware.ramp_rpm_per_step=" + Format(Firmware.RampRpmPerStep),
                "firmware.control_period_s=" + Format(Firmware.ControlPeriodS),
                "firmware.watchdog_s=" + Format(Firmware.WatchdogS),
                "firmware.encoder.firmware_slits=" + Format(Firmware.EncoderFirmwareSlits),
                "firmware.encoder.true_slits=" + Format(Firmware.EncoderTrueSlits),
                "firmware.encoder.gear_ratio=" + Format(Firmware.EncoderGearRatio),
                "firmware.encoder.edges_per_slit=" + Format(Firmware.EncoderEdgesPerSlit),
                "lidar.beam_count=" + Lidar.BeamCount.ToString(CultureInfo.InvariantCulture),
                "lidar.range_min_m=" + Format(Lidar.RangeMinM),
                "lidar.range_max_m=" + Format(Lidar.RangeMaxM),
                "lidar.publish_rate_hz=" + Format(Lidar.PublishRateHz),
                "camera.image_width_px=" + Camera.ImageWidthPx.ToString(CultureInfo.InvariantCulture),
                "camera.image_height_px=" + Camera.ImageHeightPx.ToString(CultureInfo.InvariantCulture),
                "camera.horizontal_fov_deg=" + Format(Camera.HorizontalFovDeg),
                "camera.publish_rate_hz=" + Format(Camera.PublishRateHz),
                "sonar.range_min_m=" + Format(Sonar.RangeMinM),
                "sonar.range_max_m=" + Format(Sonar.RangeMaxM),
                "sonar.field_of_view_rad=" + Format(Sonar.FieldOfViewRad),
                "sonar.range_variance_m2=" + Format(Sonar.RangeVarianceM2),
                "sonar.publish_rate_hz=" + Format(Sonar.PublishRateHz),
                "sonar.mount.forward_m=" + Format(Sonar.MountForwardM),
                "sonar.mount.side_m=" + Format(Sonar.MountSideM),
                "sonar.mount.up_m=" + Format(Sonar.MountUpM),
                "sonar.mount.yaw_deg=" + Format(Sonar.MountYawDeg),
                "sonar.mount.tilt_deg=" + Format(Sonar.MountTiltDeg),
            });
        }

        /// <summary>解決済みプロファイルの同一性確認用ハッシュ（正規化ダンプの SHA-256 先頭 12 桁）。
        /// sim と実機で同じプロファイルが解決されたかを後から照合するために使う。</summary>
        public string ComputeHash()
        {
            using (var sha = SHA256.Create())
            {
                byte[] hash = sha.ComputeHash(Encoding.UTF8.GetBytes(CanonicalDump()));
                var sb = new StringBuilder();
                for (int i = 0; i < 6; i++) sb.Append(hash[i].ToString("x2", CultureInfo.InvariantCulture));
                return sb.ToString();
            }
        }

        static string Format(float value)
        {
            return value.ToString("R", CultureInfo.InvariantCulture);
        }
    }

    public static class DiffDriveProfileResolver
    {
        public const string RobotName = "diffdrive";
        public const int SupportedSchemaVersion = 1;

        // schema として知っている葉キー（ドット区切り）。これ以外は警告して無視する。
        static readonly HashSet<string> KnownKeys = new HashSet<string>
        {
            "profile.robot", "profile.unit", "profile.schema_version",
            "vehicle.wheel_diameter_m", "vehicle.wheel_separation_m",
            "wheels.left.motor.gain", "wheels.left.motor.deadband_rad_per_s", "wheels.left.motor.time_constant_s",
            "wheels.right.motor.gain", "wheels.right.motor.deadband_rad_per_s", "wheels.right.motor.time_constant_s",
            "firmware.target_rpm_max", "firmware.ramp_rpm_per_step", "firmware.control_period_s", "firmware.watchdog_s",
            "firmware.encoder.firmware_slits", "firmware.encoder.true_slits", "firmware.encoder.gear_ratio", "firmware.encoder.edges_per_slit",
            "lidar.beam_count", "lidar.range_min_m", "lidar.range_max_m", "lidar.publish_rate_hz",
            "camera.image_width_px", "camera.image_height_px", "camera.horizontal_fov_deg", "camera.publish_rate_hz",
            "sonar.range_min_m", "sonar.range_max_m", "sonar.field_of_view_rad", "sonar.range_variance_m2", "sonar.publish_rate_hz",
            "sonar.mount.forward_m", "sonar.mount.side_m", "sonar.mount.up_m", "sonar.mount.yaw_deg", "sonar.mount.tilt_deg",
        };

        /// <summary>型式既定と個体プロファイル（どちらも null 可 = その層なし）を
        /// コード既定値の上に重ねて有効値を確定する。</summary>
        public static bool TryResolve(
            IReadOnlyDictionary<string, object> typeDefaultRoot,
            IReadOnlyDictionary<string, object> unitRoot,
            out DiffDriveResolvedProfile resolved,
            out string error)
        {
            resolved = null;
            error = null;

            var codeDefaults = DiffDriveVehicleDimensions.UrdfDefaults;
            float wheelDiameter = codeDefaults.wheelDiameter;
            float wheelSeparation = codeDefaults.wheelSeparation;
            var leftMotor = DiffDriveMotorParameters.Ideal;
            var rightMotor = DiffDriveMotorParameters.Ideal;
            var firmware = DiffDriveFirmwareParameters.Defaults;
            var lidar = DiffDriveLidarParameters.Defaults;
            var camera = DiffDriveCameraParameters.Defaults;
            var sonar = DiffDriveSonarParameters.Defaults;
            string robot = RobotName;
            string unit = "default";
            int schemaVersion = SupportedSchemaVersion;
            var warnings = new List<string>();

            foreach (var layer in new[] { typeDefaultRoot, unitRoot })
            {
                if (layer == null) continue;
                if (!TryParametersMap(layer, out var parameters, out error)) return false;
                if (!TryApplyLayer(parameters, ref robot, ref unit, ref schemaVersion,
                        ref wheelDiameter, ref wheelSeparation, ref leftMotor, ref rightMotor,
                        ref firmware, ref lidar, ref camera, ref sonar, warnings, out error))
                    return false;
            }

            // 解決後の寸法は、既存の寸法検証（TryValidate）でそのまま確かめる。
            var dimensions = codeDefaults;
            dimensions.wheelDiameter = wheelDiameter;
            dimensions.wheelSeparation = wheelSeparation;
            if (!dimensions.TryValidate(out error)) return false;
            if (!leftMotor.TryValidate("wheels.left.motor", out error)) return false;
            if (!rightMotor.TryValidate("wheels.right.motor", out error)) return false;
            if (!firmware.TryValidate(out error)) return false;
            if (!lidar.TryValidate(out error)) return false;
            if (!camera.TryValidate(out error)) return false;
            if (!sonar.TryValidate(out error)) return false;

            resolved = new DiffDriveResolvedProfile
            {
                Robot = robot,
                Unit = unit,
                SchemaVersion = schemaVersion,
                WheelDiameterM = wheelDiameter,
                WheelSeparationM = wheelSeparation,
                LeftMotor = leftMotor,
                RightMotor = rightMotor,
                Firmware = firmware,
                Lidar = lidar,
                Camera = camera,
                Sonar = sonar,
                Warnings = warnings,
            };
            return true;
        }

        static bool TryApplyLayer(
            Dictionary<string, object> parameters,
            ref string robot, ref string unit, ref int schemaVersion,
            ref float wheelDiameter, ref float wheelSeparation,
            ref DiffDriveMotorParameters leftMotor, ref DiffDriveMotorParameters rightMotor,
            ref DiffDriveFirmwareParameters firmware, ref DiffDriveLidarParameters lidar,
            ref DiffDriveCameraParameters camera, ref DiffDriveSonarParameters sonar,
            List<string> warnings, out string error)
        {
            error = null;

            // profile 節は必須（設計 §4）。robot と schema_version で読み手との取り違えを防ぐ。
            if (!TryGetMap(parameters, "profile", out var profile))
            { error = "profile 節がありません"; return false; }
            if (!TryGetLeaf(profile, "robot", out string robotValue))
            { error = "profile.robot がありません"; return false; }
            if (robotValue != RobotName)
            { error = $"profile.robot が {RobotName} ではありません: {robotValue}"; return false; }
            robot = robotValue;
            if (!TryGetLeaf(profile, "unit", out string unitValue) || unitValue.Length == 0)
            { error = "profile.unit がありません"; return false; }
            unit = unitValue;
            if (!TryGetLeaf(profile, "schema_version", out string versionValue) ||
                !int.TryParse(versionValue, NumberStyles.Integer, CultureInfo.InvariantCulture, out int version))
            { error = "profile.schema_version が整数ではありません"; return false; }
            if (version != SupportedSchemaVersion)
            { error = $"未対応の schema_version です: {version}（対応は {SupportedSchemaVersion}）"; return false; }
            schemaVersion = version;

            CollectUnknownKeys(parameters, "", warnings);

            if (!TryReadDouble(parameters, "vehicle.wheel_diameter_m", ref wheelDiameter, out error)) return false;
            if (!TryReadDouble(parameters, "vehicle.wheel_separation_m", ref wheelSeparation, out error)) return false;
            if (!TryReadMotor(parameters, "left", ref leftMotor, out error)) return false;
            if (!TryReadMotor(parameters, "right", ref rightMotor, out error)) return false;
            if (!TryReadFirmware(parameters, ref firmware, out error)) return false;
            if (!TryReadLidar(parameters, ref lidar, out error)) return false;
            if (!TryReadCamera(parameters, ref camera, out error)) return false;
            if (!TryReadSonar(parameters, ref sonar, out error)) return false;
            return true;
        }

        static bool TryReadFirmware(
            Dictionary<string, object> parameters,
            ref DiffDriveFirmwareParameters firmware, out string error)
        {
            error = null;
            float targetRpmMax = firmware.TargetRpmMax;
            float rampRpmPerStep = firmware.RampRpmPerStep;
            float controlPeriodS = firmware.ControlPeriodS;
            float watchdogS = firmware.WatchdogS;
            float firmwareSlits = firmware.EncoderFirmwareSlits;
            float trueSlits = firmware.EncoderTrueSlits;
            float gearRatio = firmware.EncoderGearRatio;
            float edgesPerSlit = firmware.EncoderEdgesPerSlit;
            if (!TryReadDouble(parameters, "firmware.target_rpm_max", ref targetRpmMax, out error)) return false;
            if (!TryReadDouble(parameters, "firmware.ramp_rpm_per_step", ref rampRpmPerStep, out error)) return false;
            if (!TryReadDouble(parameters, "firmware.control_period_s", ref controlPeriodS, out error)) return false;
            if (!TryReadDouble(parameters, "firmware.watchdog_s", ref watchdogS, out error)) return false;
            if (!TryReadDouble(parameters, "firmware.encoder.firmware_slits", ref firmwareSlits, out error)) return false;
            if (!TryReadDouble(parameters, "firmware.encoder.true_slits", ref trueSlits, out error)) return false;
            if (!TryReadDouble(parameters, "firmware.encoder.gear_ratio", ref gearRatio, out error)) return false;
            if (!TryReadDouble(parameters, "firmware.encoder.edges_per_slit", ref edgesPerSlit, out error)) return false;
            firmware = new DiffDriveFirmwareParameters
            {
                TargetRpmMax = targetRpmMax,
                RampRpmPerStep = rampRpmPerStep,
                ControlPeriodS = controlPeriodS,
                WatchdogS = watchdogS,
                EncoderFirmwareSlits = firmwareSlits,
                EncoderTrueSlits = trueSlits,
                EncoderGearRatio = gearRatio,
                EncoderEdgesPerSlit = edgesPerSlit,
            };
            return true;
        }

        static bool TryReadLidar(
            Dictionary<string, object> parameters,
            ref DiffDriveLidarParameters lidar, out string error)
        {
            error = null;
            int beamCount = lidar.BeamCount;
            float rangeMin = lidar.RangeMinM;
            float rangeMax = lidar.RangeMaxM;
            float publishRate = lidar.PublishRateHz;
            if (!TryReadInt(parameters, "lidar.beam_count", ref beamCount, out error)) return false;
            if (!TryReadDouble(parameters, "lidar.range_min_m", ref rangeMin, out error)) return false;
            if (!TryReadDouble(parameters, "lidar.range_max_m", ref rangeMax, out error)) return false;
            if (!TryReadDouble(parameters, "lidar.publish_rate_hz", ref publishRate, out error)) return false;
            lidar = new DiffDriveLidarParameters
            {
                BeamCount = beamCount,
                RangeMinM = rangeMin,
                RangeMaxM = rangeMax,
                PublishRateHz = publishRate,
            };
            return true;
        }

        static bool TryReadCamera(
            Dictionary<string, object> parameters,
            ref DiffDriveCameraParameters camera, out string error)
        {
            error = null;
            int imageWidth = camera.ImageWidthPx;
            int imageHeight = camera.ImageHeightPx;
            float horizontalFov = camera.HorizontalFovDeg;
            float publishRate = camera.PublishRateHz;
            if (!TryReadInt(parameters, "camera.image_width_px", ref imageWidth, out error)) return false;
            if (!TryReadInt(parameters, "camera.image_height_px", ref imageHeight, out error)) return false;
            if (!TryReadDouble(parameters, "camera.horizontal_fov_deg", ref horizontalFov, out error)) return false;
            if (!TryReadDouble(parameters, "camera.publish_rate_hz", ref publishRate, out error)) return false;
            camera = new DiffDriveCameraParameters
            {
                ImageWidthPx = imageWidth,
                ImageHeightPx = imageHeight,
                HorizontalFovDeg = horizontalFov,
                PublishRateHz = publishRate,
            };
            return true;
        }

        static bool TryReadSonar(
            Dictionary<string, object> parameters,
            ref DiffDriveSonarParameters sonar, out string error)
        {
            error = null;
            float rangeMin = sonar.RangeMinM;
            float rangeMax = sonar.RangeMaxM;
            float fieldOfView = sonar.FieldOfViewRad;
            float rangeVariance = sonar.RangeVarianceM2;
            float publishRate = sonar.PublishRateHz;
            float mountForward = sonar.MountForwardM;
            float mountSide = sonar.MountSideM;
            float mountUp = sonar.MountUpM;
            float mountYaw = sonar.MountYawDeg;
            float mountTilt = sonar.MountTiltDeg;
            if (!TryReadDouble(parameters, "sonar.range_min_m", ref rangeMin, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.range_max_m", ref rangeMax, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.field_of_view_rad", ref fieldOfView, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.range_variance_m2", ref rangeVariance, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.publish_rate_hz", ref publishRate, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.mount.forward_m", ref mountForward, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.mount.side_m", ref mountSide, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.mount.up_m", ref mountUp, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.mount.yaw_deg", ref mountYaw, out error)) return false;
            if (!TryReadDouble(parameters, "sonar.mount.tilt_deg", ref mountTilt, out error)) return false;
            sonar = new DiffDriveSonarParameters
            {
                RangeMinM = rangeMin,
                RangeMaxM = rangeMax,
                FieldOfViewRad = fieldOfView,
                RangeVarianceM2 = rangeVariance,
                PublishRateHz = publishRate,
                MountForwardM = mountForward,
                MountSideM = mountSide,
                MountUpM = mountUp,
                MountYawDeg = mountYaw,
                MountTiltDeg = mountTilt,
            };
            return true;
        }

        /// <summary>ドット区切りのパスで葉を引き、あれば整数として読む（小数部がある値は弾く）。
        /// 葉が無い場合は現在値を保つ（層の sparse な上書き）。</summary>
        static bool TryReadInt(
            Dictionary<string, object> parameters, string dottedPath,
            ref int target, out string error)
        {
            error = null;
            float asFloat = target;
            // 数値の読み取り自体は TryReadDouble に委ね、整数性だけをここで確かめる。
            float before = asFloat;
            if (!TryReadDouble(parameters, dottedPath, ref asFloat, out error)) return false;
            if (asFloat != before)
            {
                if (asFloat != Math.Floor(asFloat) || asFloat > int.MaxValue || asFloat < int.MinValue)
                { error = dottedPath + " が整数ではありません: " + asFloat; return false; }
                target = (int)asFloat;
            }
            return true;
        }

        static bool TryReadMotor(
            Dictionary<string, object> parameters, string side,
            ref DiffDriveMotorParameters motor, out string error)
        {
            error = null;
            string prefix = "wheels." + side + ".motor";
            float gain = motor.Gain;
            float deadband = motor.DeadbandRadPerSec;
            float timeConstant = motor.TimeConstantSec;
            if (!TryReadDouble(parameters, prefix + ".gain", ref gain, out error)) return false;
            if (!TryReadDouble(parameters, prefix + ".deadband_rad_per_s", ref deadband, out error)) return false;
            if (!TryReadDouble(parameters, prefix + ".time_constant_s", ref timeConstant, out error)) return false;
            motor = new DiffDriveMotorParameters
            {
                Gain = gain,
                DeadbandRadPerSec = deadband,
                TimeConstantSec = timeConstant,
            };
            return true;
        }

        /// <summary>ドット区切りのパスで葉を引き、あれば有限な double として読む。
        /// 葉が無い場合は現在値を保つ（層の sparse な上書き）。</summary>
        static bool TryReadDouble(
            Dictionary<string, object> parameters, string dottedPath,
            ref float target, out string error)
        {
            error = null;
            object node = parameters;
            foreach (string part in dottedPath.Split('.'))
            {
                if (!(node is Dictionary<string, object> map)) { return true; }
                if (!map.TryGetValue(part, out node)) { return true; }
            }
            if (!(node is string leaf))
            { error = dottedPath + " がスカラー値ではありません"; return false; }
            if (!double.TryParse(leaf, NumberStyles.Float, CultureInfo.InvariantCulture, out double value) ||
                double.IsNaN(value) || double.IsInfinity(value))
            { error = dottedPath + " が有限な数値ではありません: " + leaf; return false; }
            target = (float)value;
            return true;
        }

        static void CollectUnknownKeys(Dictionary<string, object> map, string prefix, List<string> warnings)
        {
            foreach (var kv in map)
            {
                string path = prefix.Length == 0 ? kv.Key : prefix + "." + kv.Key;
                if (kv.Value is Dictionary<string, object> child)
                    CollectUnknownKeys(child, path, warnings);
                else if (!KnownKeys.Contains(path))
                    warnings.Add("未知のキー " + path + " は無視します");
            }
        }

        /// <summary>トップレベルのノード名（/**）の下の ros__parameters を辿る。</summary>
        static bool TryParametersMap(
            IReadOnlyDictionary<string, object> root,
            out Dictionary<string, object> parameters, out string error)
        {
            parameters = null;
            error = null;
            if (root.Count == 0) { error = "プロファイルが空です"; return false; }
            foreach (var kv in root)
            {
                if (kv.Value is Dictionary<string, object> nodeMap &&
                    nodeMap.TryGetValue("ros__parameters", out object p) &&
                    p is Dictionary<string, object> found)
                {
                    parameters = found;
                    return true;
                }
            }
            error = "ros__parameters が見つかりません（ROS 2 パラメータ YAML の形が必要です）";
            return false;
        }

        static bool TryGetMap(Dictionary<string, object> map, string key, out Dictionary<string, object> child)
        {
            child = null;
            return map.TryGetValue(key, out object value) &&
                   (child = value as Dictionary<string, object>) != null;
        }

        static bool TryGetLeaf(Dictionary<string, object> map, string key, out string leaf)
        {
            leaf = null;
            return map.TryGetValue(key, out object value) && (leaf = value as string) != null;
        }
    }

    /// <summary>プロファイルファイルの読み込み（IO と形式のエラーを分けて返す）。</summary>
    public static class DiffDriveProfileFile
    {
        public static bool TryLoad(string path, out Dictionary<string, object> root, out string error)
        {
            root = null;
            error = null;
            string text;
            try
            {
                text = File.ReadAllText(path);
            }
            catch (Exception e)
            {
                error = $"プロファイルを読めません: {path}: {e.Message}";
                return false;
            }
            try
            {
                root = DiffDriveProfileYaml.Parse(text);
            }
            catch (FormatException e)
            {
                error = $"プロファイルの形式が不正です: {path}: {e.Message}";
                return false;
            }
            return true;
        }
    }
}
