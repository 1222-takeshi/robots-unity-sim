// 個体プロファイルを読み、解決した有効値を車体へ適用する（設計書 §7.2）。
// 責務は次の4つに限る：ファイルの読み込みと検証、層の解決、対象への適用、記録。
// 適用先は DiffDriveVehicle の dimensions（wheelDiameter / wheelSeparation）、
// 左右 DiffDriveWheel の wheelRadius と motor* 項目に加え、段階2からは
// VirtualPicoBehaviour の幾何（wheelRadius / wheelSeparation）とファームウェア量、
// DiffDriveLidarPublisher の lidar 節、DiffDriveCameraPublisher の camera 節、
// DiffDriveSonarPublisher の sonar 節も対象にする（いずれも Awake の時点では
// 対象コンポーネントより先に動くため、生成前の設定として反映される）。
//
// パスの指定（設計 §7.2 の流儀）:
//   - プレーヤー: 起動引数 -profile <path>（個体プロファイル。DiffDrivePlayerConfig 経由）
//   - Editor: このコンポーネントのシリアライズ項目 unitProfilePath
//   - 未指定なら型式既定のみ。相対パスはカレントディレクトリと、
//     Application.dataPath の祖先（リポジトリルート方向）から探す。
// 読み込み失敗時の扱い（移行時の決定）:
//   - 指定された個体プロファイルが無い・不正な場合は、エラーを出して止める
//     （既定値で静かに続行しない。実機側の安全側の流儀に合わせる）。
//   - 型式既定が見つからない場合だけ、警告を出してコード既定値で続行する
//     （型式既定の内容はコード既定値と同値に保つため、従来動作は変わらない）。
using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using Robots.DiffDrive.Vehicle;

namespace Robots.DiffDrive
{
    [DefaultExecutionOrder(-500)] // DiffDrivePlayerConfig (-1000) の後、物理開始より前
    public sealed class DiffDriveProfileLoader : MonoBehaviour
    {
        /// <summary>型式既定プロファイルのリポジトリ相対パス。</summary>
        public const string DefaultTypeDefaultPath = "profiles/diffdrive/default.yaml";

        [Tooltip("適用先の車体。未設定なら同じ GameObject、次にシーン内から探す")]
        public DiffDriveVehicle vehicle;

        [Tooltip("型式既定プロファイルのパス（リポジトリ相対または絶対）")]
        public string typeDefaultProfilePath = DefaultTypeDefaultPath;

        [Tooltip("個体プロファイルのパス（任意）。プレーヤーでは -profile が優先する")]
        public string unitProfilePath = "";

        /// <summary>Awake で適用した解決済みプロファイル。未適用なら null。</summary>
        public DiffDriveResolvedProfile Resolved { get; private set; }
        public bool Applied => Resolved != null;

        void Awake()
        {
            var target = ResolveVehicle();
            if (target == null)
            {
                Debug.LogError("[DiffDrive] profile loader: DiffDriveVehicle が見つかりません", this);
                return;
            }

            string unitPath = unitProfilePath;
            var config = DiffDrivePlayerConfig.Instance;
            if (config != null && !string.IsNullOrEmpty(config.ProfilePath))
                unitPath = config.ProfilePath;

            if (!TryLoadAndApply(target, unitPath, out string error))
            {
                Debug.LogError("[DiffDrive] profile load failed: " + error, this);
                throw new InvalidOperationException("プロファイルの読み込みに失敗しました: " + error);
            }
        }

        /// <summary>型式既定と個体プロファイル（unitPath、空ならなし）を読み、
        /// 解決した有効値を車体へ適用する。失敗時は error を返して false。</summary>
        public bool TryLoadAndApply(DiffDriveVehicle target, string unitPath, out string error)
        {
            error = null;
            if (target == null) { error = "適用先の DiffDriveVehicle がありません"; return false; }

            Dictionary<string, object> typeRoot = null;
            string typeSource = "code-defaults";
            string typeFullPath = FindProfileFile(typeDefaultProfilePath);
            if (typeFullPath != null)
            {
                if (!DiffDriveProfileFile.TryLoad(typeFullPath, out typeRoot, out error)) return false;
                typeSource = typeFullPath;
            }
            else
            {
                Debug.LogWarning("[DiffDrive] profile: 型式既定が見つからないためコード既定値で続行します: "
                    + typeDefaultProfilePath, this);
            }

            Dictionary<string, object> unitRoot = null;
            string unitSource = "";
            if (!string.IsNullOrEmpty(unitPath))
            {
                string unitFullPath = FindProfileFile(unitPath);
                if (unitFullPath == null)
                { error = "個体プロファイルが見つかりません: " + unitPath; return false; }
                if (!DiffDriveProfileFile.TryLoad(unitFullPath, out unitRoot, out error)) return false;
                unitSource = unitFullPath;
            }

            if (!DiffDriveProfileResolver.TryResolve(typeRoot, unitRoot, out var resolved, out error))
                return false;

            ApplyResolved(target, resolved);
            string peripherals = ApplyPeripherals(target, resolved);
            Resolved = resolved;
            if (peripherals.Length > 0)
                Debug.Log("[DiffDrive] profile peripherals: " + peripherals, this);

            foreach (string warning in resolved.Warnings)
                Debug.LogWarning("[DiffDrive] profile: " + warning, this);
            Debug.Log(
                $"[DiffDrive] profile robot={resolved.Robot} unit={resolved.Unit} schema={resolved.SchemaVersion} " +
                $"type={typeSource} unitFile={(unitSource.Length == 0 ? "none" : unitSource)} " +
                $"wheelDiameter={Format(resolved.WheelDiameterM)} wheelSeparation={Format(resolved.WheelSeparationM)} " +
                $"leftMotor=({Format(resolved.LeftMotor.Gain)},{Format(resolved.LeftMotor.DeadbandRadPerSec)},{Format(resolved.LeftMotor.TimeConstantSec)}) " +
                $"rightMotor=({Format(resolved.RightMotor.Gain)},{Format(resolved.RightMotor.DeadbandRadPerSec)},{Format(resolved.RightMotor.TimeConstantSec)}) " +
                $"hash={resolved.ComputeHash()}", this);
            return true;
        }

        /// <summary>解決済みプロファイルを車体へ書き込む。寸法は車体の現在値を土台に
        /// プロファイル対象の2量だけを差し替え、寸法から決まる位置（車輪・キャスター・
        /// base_footprint・ルート高さ）も寸法に合わせる。
        /// 見た目のメッシュ（車輪・シャーシのスケール）は生成時の寸法のまま。</summary>
        public void ApplyResolved(DiffDriveVehicle target, DiffDriveResolvedProfile resolved)
        {
            if (target == null) throw new ArgumentNullException(nameof(target));
            if (resolved == null) throw new ArgumentNullException(nameof(resolved));
            if (target.leftWheel == null || target.rightWheel == null)
                throw new InvalidOperationException("左右の DiffDriveWheel が設定されていません");

            var dimensions = target.dimensions;
            dimensions.wheelDiameter = resolved.WheelDiameterM;
            dimensions.wheelSeparation = resolved.WheelSeparationM;
            if (!dimensions.TryValidate(out string error))
                throw new ArgumentException(error, nameof(resolved));
            target.dimensions = dimensions;

            ApplyWheel(target.leftWheel, resolved.LeftMotor, dimensions.WheelRadius);
            ApplyWheel(target.rightWheel, resolved.RightMotor, dimensions.WheelRadius);
            target.leftWheel.transform.localPosition = dimensions.LeftWheelPosition;
            target.rightWheel.transform.localPosition = dimensions.RightWheelPosition;
            if (target.baseFootprint != null)
                target.baseFootprint.localPosition = dimensions.BaseFootprintPosition;
            var caster = target.transform.Find(DiffDriveVehicleBuilder.CasterName);
            if (caster != null) caster.localPosition = dimensions.CasterPosition;

            Vector3 rootPosition = target.transform.localPosition;
            rootPosition.y = dimensions.WheelRadius;
            target.transform.localPosition = rootPosition;
        }

        static void ApplyWheel(DiffDriveWheel wheel, DiffDriveMotorParameters motor, float wheelRadius)
        {
            wheel.wheelRadius = wheelRadius;
            wheel.motorGain = motor.Gain;
            wheel.motorDeadbandRadPerSec = motor.DeadbandRadPerSec;
            wheel.motorTimeConstantSec = motor.TimeConstantSec;
        }

        /// <summary>解決済みプロファイルを周辺コンポーネントへ適用する：
        /// VirtualPicoBehaviour（車体ルート上、無ければシーン内）の幾何とファームウェア量、
        /// LiDAR・camera・sonar パブリッシャ（車体内、無ければシーン内）の各プロファイル節。
        /// 対象が無いシーン（テスト用の素の車体など）では、その分を飛ばす。
        /// 適用した内容の要約を返す（何も無ければ空文字列）。</summary>
        public string ApplyPeripherals(DiffDriveVehicle target, DiffDriveResolvedProfile resolved)
        {
            if (target == null) throw new ArgumentNullException(nameof(target));
            if (resolved == null) throw new ArgumentNullException(nameof(resolved));
            var parts = new List<string>();

            var pico = FindVirtualPico(target);
            if (pico != null)
            {
                ApplyToVirtualPico(pico, resolved);
                parts.Add($"pico wheelRadius={Format(resolved.WheelDiameterM * 0.5f)} "
                    + $"wheelSeparation={Format(resolved.WheelSeparationM)} "
                    + $"watchdog={Format(resolved.Firmware.WatchdogS)}");
            }

            var lidar = FindLidarPublisher(target);
            if (lidar != null)
            {
                ApplyToLidar(lidar, resolved);
                parts.Add($"lidar beams={resolved.Lidar.BeamCount} "
                    + $"range=({Format(resolved.Lidar.RangeMinM)},{Format(resolved.Lidar.RangeMaxM)}) "
                    + $"rate={Format(resolved.Lidar.PublishRateHz)}");
            }

            var camera = FindCameraPublisher(target);
            if (camera != null)
            {
                ApplyToCamera(camera, resolved);
                parts.Add($"camera {resolved.Camera.ImageWidthPx}x{resolved.Camera.ImageHeightPx} "
                    + $"fov={Format(resolved.Camera.HorizontalFovDeg)} rate={Format(resolved.Camera.PublishRateHz)}");
            }

            var sonars = FindSonarPublishers(target);
            if (sonars.Length > 0)
            {
                foreach (var sonar in sonars)
                    ApplyToSonar(sonar, resolved);
                parts.Add($"sonar x{sonars.Length} "
                    + $"range=({Format(resolved.Sonar.RangeMinM)},{Format(resolved.Sonar.RangeMaxM)}) "
                    + $"rate={Format(resolved.Sonar.PublishRateHz)}");
            }
            return string.Join(" ", parts);
        }

        /// <summary>仮想 Pico へ幾何（半径は直径の半分）とファームウェア量を反映する。
        /// コア生成後（Awake 後）に呼ばれた場合は例外にする（静かに食い違わせない）。</summary>
        public void ApplyToVirtualPico(VirtualPicoBehaviour pico, DiffDriveResolvedProfile resolved)
        {
            if (pico == null) throw new ArgumentNullException(nameof(pico));
            if (resolved == null) throw new ArgumentNullException(nameof(resolved));
            if (!pico.ConfigureProfile(resolved.WheelDiameterM * 0.5, resolved.WheelSeparationM, resolved.Firmware))
                throw new InvalidOperationException(
                    "VirtualPicoBehaviour が生成済みのため、プロファイルを反映できませんでした");
        }

        /// <summary>LiDAR パブリッシャへ lidar 節を反映する。</summary>
        public void ApplyToLidar(DiffDriveLidarPublisher lidar, DiffDriveResolvedProfile resolved)
        {
            if (lidar == null) throw new ArgumentNullException(nameof(lidar));
            if (resolved == null) throw new ArgumentNullException(nameof(resolved));
            lidar.beamCount = resolved.Lidar.BeamCount;
            lidar.rangeMin = resolved.Lidar.RangeMinM;
            lidar.rangeMax = resolved.Lidar.RangeMaxM;
            lidar.publishRateHz = resolved.Lidar.PublishRateHz;
        }

        /// <summary>カメラパブリッシャへ camera 節を反映する。</summary>
        public void ApplyToCamera(DiffDriveCameraPublisher camera, DiffDriveResolvedProfile resolved)
        {
            if (camera == null) throw new ArgumentNullException(nameof(camera));
            if (resolved == null) throw new ArgumentNullException(nameof(resolved));
            camera.imageWidth = resolved.Camera.ImageWidthPx;
            camera.imageHeight = resolved.Camera.ImageHeightPx;
            camera.horizontalFovDeg = resolved.Camera.HorizontalFovDeg;
            camera.publishRateHz = resolved.Camera.PublishRateHz;
        }

        /// <summary>ソナーパブリッシャの測距設定と取り付け位置・姿勢へ sonar 節を反映する。</summary>
        public void ApplyToSonar(DiffDriveSonarPublisher sonar, DiffDriveResolvedProfile resolved)
        {
            if (sonar == null) throw new ArgumentNullException(nameof(sonar));
            if (resolved == null) throw new ArgumentNullException(nameof(resolved));
            var settings = resolved.Sonar;
            sonar.rangeMin = settings.RangeMinM;
            sonar.rangeMax = settings.RangeMaxM;
            sonar.fieldOfViewRad = settings.FieldOfViewRad;
            sonar.rangeVariance = settings.RangeVarianceM2;
            sonar.publishRateHz = settings.PublishRateHz;

            var mount = sonar.transform;
            int sign = Math.Sign(mount.localPosition.x);
            mount.localPosition = new Vector3(sign * settings.MountSideM, settings.MountUpM, settings.MountForwardM);
            mount.localRotation = Quaternion.Euler(-settings.MountTiltDeg, sign * settings.MountYawDeg, 0f);
        }

        VirtualPicoBehaviour FindVirtualPico(DiffDriveVehicle target)
        {
            var onRoot = target.GetComponent<VirtualPicoBehaviour>();
            if (onRoot != null) return onRoot;
            return FindObjectOfType<VirtualPicoBehaviour>();
        }

        DiffDriveLidarPublisher FindLidarPublisher(DiffDriveVehicle target)
        {
            if (target.laserFrame != null)
            {
                var onLaser = target.laserFrame.GetComponent<DiffDriveLidarPublisher>();
                if (onLaser != null) return onLaser;
            }
            return FindObjectOfType<DiffDriveLidarPublisher>();
        }

        DiffDriveCameraPublisher FindCameraPublisher(DiffDriveVehicle target)
        {
            var onVehicle = target.GetComponentInChildren<DiffDriveCameraPublisher>(true);
            if (onVehicle != null) return onVehicle;
            return FindObjectOfType<DiffDriveCameraPublisher>();
        }

        DiffDriveSonarPublisher[] FindSonarPublishers(DiffDriveVehicle target)
        {
            var onVehicle = target.GetComponentsInChildren<DiffDriveSonarPublisher>(true);
            if (onVehicle.Length > 0) return onVehicle;
            return FindObjectsOfType<DiffDriveSonarPublisher>();
        }

        DiffDriveVehicle ResolveVehicle()
        {
            if (vehicle != null) return vehicle;
            var onSelf = GetComponent<DiffDriveVehicle>();
            if (onSelf != null) return onSelf;
            return FindObjectOfType<DiffDriveVehicle>();
        }

        /// <summary>プロファイルファイルの実在パスを返す。絶対パスはそのまま、
        /// 相対パスはカレントディレクトリ → Application.dataPath の祖先の順に探す
        /// （Editor では unity/Assets の祖先にリポジトリルートがある）。</summary>
        public static string FindProfileFile(string path)
        {
            if (string.IsNullOrEmpty(path)) return null;
            if (Path.IsPathRooted(path)) return File.Exists(path) ? path : null;

            string fromCwd = Path.GetFullPath(path);
            if (File.Exists(fromCwd)) return fromCwd;

            var dir = new DirectoryInfo(Application.dataPath);
            for (int i = 0; i < 8 && dir != null; i++)
            {
                string candidate = Path.Combine(dir.FullName, path);
                if (File.Exists(candidate)) return candidate;
                dir = dir.Parent;
            }
            return null;
        }

        static string Format(float value)
        {
            return value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        }
    }
}
