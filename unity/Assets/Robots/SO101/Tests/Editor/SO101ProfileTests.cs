using System;
using System.Collections.Generic;
using System.IO;
using NUnit.Framework;
using UnityEngine;

namespace Robots.SO101.Tests
{
    public class SO101ProfileTests
    {
        const float Tol = 0.0001f;

        const string UnitYaml = @"
/**:
  ros__parameters:
    profile:
      robot: so101
      unit: unit-test
      schema_version: 1
    joints:
      shoulder_pan:
        drive:
          damping: 350.0
    servo:
      goal_speed: 800
";

        // ROS 側テスト（ros2_ws/src/so101_hardware/test/test_profile.py）と共有する
        // 突合用フィクスチャと、正規化ダンプ／ハッシュのゴールデン（設計書 §8）。
        // どちらかを変えたら両側のテストを直すこと。
        const string ReconcileUnitYaml = @"
/**:
  ros__parameters:
    profile:
      robot: so101
      unit: unit-reconcile
      schema_version: 1
    joints:
      shoulder_pan:
        drive:
          damping: 350.0
      elbow_flex:
        drive:
          stiffness: 8000.0
      gripper:
        drive:
          sign: -1
    servo:
      goal_speed: 800
";

        static readonly string[] ExpectedDefaultDump =
        {
            "profile.robot=so101",
            "profile.unit=default",
            "profile.schema_version=1",
            "joints.shoulder_pan.drive.stiffness=10000",
            "joints.shoulder_pan.drive.damping=400",
            "joints.shoulder_pan.drive.force_limit_nm=10",
            "joints.shoulder_pan.drive.joint_friction=0.05",
            "joints.shoulder_pan.drive.angular_damping=0.05",
            "joints.shoulder_pan.drive.sign=1",
            "joints.shoulder_lift.drive.stiffness=40000",
            "joints.shoulder_lift.drive.damping=400",
            "joints.shoulder_lift.drive.force_limit_nm=10",
            "joints.shoulder_lift.drive.joint_friction=0.05",
            "joints.shoulder_lift.drive.angular_damping=0.05",
            "joints.shoulder_lift.drive.sign=1",
            "joints.elbow_flex.drive.stiffness=10000",
            "joints.elbow_flex.drive.damping=100",
            "joints.elbow_flex.drive.force_limit_nm=10",
            "joints.elbow_flex.drive.joint_friction=0.05",
            "joints.elbow_flex.drive.angular_damping=0.05",
            "joints.elbow_flex.drive.sign=1",
            "joints.wrist_flex.drive.stiffness=10000",
            "joints.wrist_flex.drive.damping=100",
            "joints.wrist_flex.drive.force_limit_nm=10",
            "joints.wrist_flex.drive.joint_friction=0.05",
            "joints.wrist_flex.drive.angular_damping=0.05",
            "joints.wrist_flex.drive.sign=1",
            "joints.wrist_roll.drive.stiffness=10000",
            "joints.wrist_roll.drive.damping=100",
            "joints.wrist_roll.drive.force_limit_nm=10",
            "joints.wrist_roll.drive.joint_friction=0.05",
            "joints.wrist_roll.drive.angular_damping=0.05",
            "joints.wrist_roll.drive.sign=1",
            "joints.gripper.drive.stiffness=10000",
            "joints.gripper.drive.damping=100",
            "joints.gripper.drive.force_limit_nm=10",
            "joints.gripper.drive.joint_friction=0.05",
            "joints.gripper.drive.angular_damping=0.05",
            "joints.gripper.drive.sign=1",
            "servo.goal_speed=1000",
            "servo.goal_acc=50",
        };

        static readonly string[] ExpectedUnitDump =
        {
            "profile.robot=so101",
            "profile.unit=unit-reconcile",
            "profile.schema_version=1",
            "joints.shoulder_pan.drive.stiffness=10000",
            "joints.shoulder_pan.drive.damping=350",
            "joints.shoulder_pan.drive.force_limit_nm=10",
            "joints.shoulder_pan.drive.joint_friction=0.05",
            "joints.shoulder_pan.drive.angular_damping=0.05",
            "joints.shoulder_pan.drive.sign=1",
            "joints.shoulder_lift.drive.stiffness=40000",
            "joints.shoulder_lift.drive.damping=400",
            "joints.shoulder_lift.drive.force_limit_nm=10",
            "joints.shoulder_lift.drive.joint_friction=0.05",
            "joints.shoulder_lift.drive.angular_damping=0.05",
            "joints.shoulder_lift.drive.sign=1",
            "joints.elbow_flex.drive.stiffness=8000",
            "joints.elbow_flex.drive.damping=100",
            "joints.elbow_flex.drive.force_limit_nm=10",
            "joints.elbow_flex.drive.joint_friction=0.05",
            "joints.elbow_flex.drive.angular_damping=0.05",
            "joints.elbow_flex.drive.sign=1",
            "joints.wrist_flex.drive.stiffness=10000",
            "joints.wrist_flex.drive.damping=100",
            "joints.wrist_flex.drive.force_limit_nm=10",
            "joints.wrist_flex.drive.joint_friction=0.05",
            "joints.wrist_flex.drive.angular_damping=0.05",
            "joints.wrist_flex.drive.sign=1",
            "joints.wrist_roll.drive.stiffness=10000",
            "joints.wrist_roll.drive.damping=100",
            "joints.wrist_roll.drive.force_limit_nm=10",
            "joints.wrist_roll.drive.joint_friction=0.05",
            "joints.wrist_roll.drive.angular_damping=0.05",
            "joints.wrist_roll.drive.sign=1",
            "joints.gripper.drive.stiffness=10000",
            "joints.gripper.drive.damping=100",
            "joints.gripper.drive.force_limit_nm=10",
            "joints.gripper.drive.joint_friction=0.05",
            "joints.gripper.drive.angular_damping=0.05",
            "joints.gripper.drive.sign=-1",
            "servo.goal_speed=800",
            "servo.goal_acc=50",
        };

        // ---------- YAML パーサ ----------

        [Test]
        public void Yaml_ParsesNestedMapsScalarsAndComments()
        {
            var root = SO101ProfileYaml.Parse(
                "# 先頭コメント\n" +
                "/**:\n" +
                "  ros__parameters:\n" +
                "    joints:\n" +
                "      shoulder_pan:\n" +
                "        drive:\n" +
                "          damping: 400.0 # 肩だけ強め\n");

            var parameters = ParametersOf(root);
            var joints = (Dictionary<string, object>)parameters["joints"];
            var pan = (Dictionary<string, object>)joints["shoulder_pan"];
            var drive = (Dictionary<string, object>)pan["drive"];
            Assert.AreEqual("400.0", drive["damping"]);
        }

        [Test]
        public void Yaml_RejectsDuplicateKey()
        {
            Assert.Throws<FormatException>(() => SO101ProfileYaml.Parse("a:\n  b: 1\n  b: 2\n"));
        }

        [Test]
        public void Yaml_RejectsChildUnderScalar()
        {
            Assert.Throws<FormatException>(() => SO101ProfileYaml.Parse("a: 1\n  b: 2\n"));
        }

        // ---------- 層の解決 ----------

        [Test]
        public void Resolver_NoFiles_CodeDefaults()
        {
            Assert.IsTrue(SO101ProfileResolver.TryResolve(null, null, out var resolved, out string error), error);
            Assert.AreEqual("so101", resolved.Robot);
            Assert.AreEqual("default", resolved.Unit);
            Assert.AreEqual(1, resolved.SchemaVersion);
            AssertDrivesMatchCodeDefaults(resolved);
            Assert.AreEqual(1000, resolved.GoalSpeed);
            Assert.AreEqual(50, resolved.GoalAcc);
            Assert.IsEmpty(resolved.Warnings);
        }

        [Test]
        public void Resolver_TypeDefaultFile_MatchesCodeDefaults()
        {
            // リポジトリに置いた型式既定そのものが、コード既定と同値に解決されること
            // （プロファイル経路でも従来動作が変わらないことの担保）。
            string path = SO101ProfileLoader.FindProfileFile(SO101ProfileLoader.DefaultTypeDefaultPath);
            Assert.IsNotNull(path, "型式既定ファイルが見つかりません");
            Assert.IsTrue(SO101ProfileFile.TryLoad(path, out var root, out string loadError), loadError);
            Assert.IsTrue(SO101ProfileResolver.TryResolve(root, null, out var resolved, out string error), error);

            Assert.AreEqual("default", resolved.Unit);
            AssertDrivesMatchCodeDefaults(resolved);
            Assert.AreEqual(1000, resolved.GoalSpeed);
            Assert.AreEqual(50, resolved.GoalAcc);
            Assert.IsEmpty(resolved.Warnings);
        }

        [Test]
        public void Resolver_UnitOverridesOnlySpecifiedKeys()
        {
            var unit = SO101ProfileYaml.Parse(UnitYaml);
            Assert.IsTrue(SO101ProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);

            Assert.AreEqual("unit-test", resolved.Unit);
            Assert.AreEqual(350f, resolved.Drives["shoulder_pan"].Damping, Tol);
            Assert.AreEqual(800, resolved.GoalSpeed);
            // 書いていない量は下の層（コード既定）のまま
            Assert.AreEqual(400f, resolved.Drives["shoulder_lift"].Damping, Tol);
            Assert.AreEqual(10000f, resolved.Drives["shoulder_pan"].Stiffness, Tol);
            Assert.AreEqual(50, resolved.GoalAcc);
        }

        [Test]
        public void Resolver_RejectsRobotMismatch()
        {
            var unit = SO101ProfileYaml.Parse(UnitYaml.Replace("robot: so101", "robot: diffdrive"));
            Assert.IsFalse(SO101ProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("profile.robot", error);
        }

        [Test]
        public void Resolver_RejectsUnsupportedSchemaVersion()
        {
            var unit = SO101ProfileYaml.Parse(UnitYaml.Replace("schema_version: 1", "schema_version: 2"));
            Assert.IsFalse(SO101ProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("schema_version", error);
        }

        [Test]
        public void Resolver_RejectsMissingProfileSection()
        {
            var unit = SO101ProfileYaml.Parse("/**:\n  ros__parameters:\n    servo:\n      goal_speed: 800\n");
            Assert.IsFalse(SO101ProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("profile", error);
        }

        [Test]
        public void Resolver_RejectsNegativeDamping()
        {
            var unit = SO101ProfileYaml.Parse(UnitYaml.Replace("damping: 350.0", "damping: -1.0"));
            Assert.IsFalse(SO101ProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("damping", error);
        }

        [Test]
        public void Resolver_RejectsInvalidSign()
        {
            var unit = SO101ProfileYaml.Parse(UnitYaml.Replace("damping: 350.0", "sign: 2"));
            Assert.IsFalse(SO101ProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("sign", error);
        }

        [Test]
        public void Resolver_RejectsGoalSpeedOutOfRange()
        {
            var unit = SO101ProfileYaml.Parse(UnitYaml.Replace("goal_speed: 800", "goal_speed: 3401"));
            Assert.IsFalse(SO101ProfileResolver.TryResolve(null, unit, out _, out string error));
            StringAssert.Contains("goal_speed", error);
        }

        [Test]
        public void Resolver_UnknownJointWarnsButResolves()
        {
            var unit = SO101ProfileYaml.Parse(UnitYaml.Replace(
                "    servo:\n",
                "      elbow:\n        drive:\n          stiffness: 1.0\n    servo:\n"));
            Assert.IsTrue(SO101ProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);
            Assert.IsNotEmpty(resolved.Warnings);
            StringAssert.Contains("elbow", string.Join("\n", resolved.Warnings));
        }

        // ---------- 解決の一致（§8、ROS 側と共有するゴールデン） ----------

        [Test]
        public void Reconcile_TypeDefaultDumpMatchesGolden()
        {
            string typePath = SO101ProfileLoader.FindProfileFile(SO101ProfileLoader.DefaultTypeDefaultPath);
            Assert.IsNotNull(typePath, "型式既定ファイルが見つかりません");
            Assert.IsTrue(SO101ProfileFile.TryLoad(typePath, out var typeRoot, out string loadError), loadError);
            Assert.IsTrue(SO101ProfileResolver.TryResolve(typeRoot, null, out var resolved, out string error), error);

            Assert.AreEqual(string.Join("\n", ExpectedDefaultDump), resolved.CanonicalDump());
            Assert.AreEqual("def19c8f6c18", resolved.ComputeHash());
        }

        [Test]
        public void Reconcile_UnitDumpMatchesGolden()
        {
            string typePath = SO101ProfileLoader.FindProfileFile(SO101ProfileLoader.DefaultTypeDefaultPath);
            Assert.IsTrue(SO101ProfileFile.TryLoad(typePath, out var typeRoot, out string loadError), loadError);
            var unit = SO101ProfileYaml.Parse(ReconcileUnitYaml);
            Assert.IsTrue(SO101ProfileResolver.TryResolve(typeRoot, unit, out var resolved, out string error), error);

            Assert.AreEqual(string.Join("\n", ExpectedUnitDump), resolved.CanonicalDump());
            Assert.AreEqual("2b870cdf903d", resolved.ComputeHash());
        }

        // ---------- ドライブ設定への適用 ----------

        [Test]
        public void Loader_ApplyResolved_DefaultLeavesConfigUnchanged()
        {
            var config = ScriptableObject.CreateInstance<SO101DriveConfig>();
            var loaderGo = NewLoaderGameObject(out var loader);
            try
            {
                Assert.IsTrue(SO101ProfileResolver.TryResolve(null, null, out var resolved, out string error), error);

                loader.ApplyResolved(config, resolved);

                foreach (var joint in SO101DriveConfig.CreateDefaultJoints())
                {
                    var entry = config.Find(joint.jointName);
                    Assert.IsNotNull(entry, joint.jointName);
                    Assert.AreEqual(joint.stiffness, entry.stiffness, Tol);
                    Assert.AreEqual(joint.damping, entry.damping, Tol);
                    Assert.AreEqual(joint.forceLimit, entry.forceLimit, Tol);
                    Assert.AreEqual(joint.jointFriction, entry.jointFriction, Tol);
                    Assert.AreEqual(joint.angularDamping, entry.angularDamping, Tol);
                    Assert.AreEqual(joint.sign, entry.sign);
                }
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(config);
                UnityEngine.Object.DestroyImmediate(loaderGo);
            }
        }

        [Test]
        public void Loader_ApplyResolved_UnitChangesOnlySpecified()
        {
            var config = ScriptableObject.CreateInstance<SO101DriveConfig>();
            var loaderGo = NewLoaderGameObject(out var loader);
            try
            {
                var unit = SO101ProfileYaml.Parse(ReconcileUnitYaml);
                Assert.IsTrue(SO101ProfileResolver.TryResolve(null, unit, out var resolved, out string error), error);

                loader.ApplyResolved(config, resolved);

                Assert.AreEqual(350f, config.Find("shoulder_pan").damping, Tol);
                Assert.AreEqual(8000f, config.Find("elbow_flex").stiffness, Tol);
                Assert.AreEqual(-1, config.Find("gripper").sign);
                // 書いていない量は既定のまま
                Assert.AreEqual(400f, config.Find("shoulder_lift").damping, Tol);
                Assert.AreEqual(10000f, config.Find("shoulder_pan").stiffness, Tol);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(config);
                UnityEngine.Object.DestroyImmediate(loaderGo);
            }
        }

        [Test]
        public void Loader_TryLoadAndApply_DoesNotMutateOriginalConfig()
        {
            var go = new GameObject("arm-test");
            go.SetActive(false);   // SO101Arm の Awake を走らせない
            string tempPath = Path.Combine(Path.GetTempPath(), "so101-unit-test-" + Guid.NewGuid().ToString("N") + ".yaml");
            var original = ScriptableObject.CreateInstance<SO101DriveConfig>();
            SO101Arm arm = null;
            try
            {
                File.WriteAllText(tempPath, UnitYaml);
                arm = go.AddComponent<SO101Arm>();
                arm.driveConfig = original;
                var loader = go.AddComponent<SO101ProfileLoader>();

                Assert.IsTrue(loader.TryLoadAndApply(arm, tempPath, out string error), error);

                Assert.AreEqual("unit-test", loader.Resolved.Unit);
                // 適用先は実行時コピーで、元の設定（共有アセット相当）は書き換わらない
                Assert.AreNotSame(original, arm.driveConfig);
                Assert.AreEqual(350f, arm.driveConfig.Find("shoulder_pan").damping, Tol);
                Assert.AreEqual(400f, original.Find("shoulder_pan").damping, Tol);
            }
            finally
            {
                if (arm != null && arm.driveConfig != null && arm.driveConfig != original)
                    UnityEngine.Object.DestroyImmediate(arm.driveConfig);
                UnityEngine.Object.DestroyImmediate(go);
                UnityEngine.Object.DestroyImmediate(original);
                if (File.Exists(tempPath)) File.Delete(tempPath);
            }
        }

        [Test]
        public void Loader_TryLoadAndApply_MissingUnitFile_Fails()
        {
            var go = new GameObject("arm-test");
            go.SetActive(false);
            try
            {
                var arm = go.AddComponent<SO101Arm>();
                var loader = go.AddComponent<SO101ProfileLoader>();
                string missing = Path.Combine(Path.GetTempPath(), "so101-no-such-unit.yaml");
                Assert.IsFalse(loader.TryLoadAndApply(arm, missing, out string error));
                StringAssert.Contains("見つかりません", error);
            }
            finally { UnityEngine.Object.DestroyImmediate(go); }
        }

        // ---------- コード既定の一本化（damping / stiffness） ----------

        [Test]
        public void DriveConfig_CreateDefaultJoints_MatchesShippedAsset()
        {
            // アセット（現在の正）では shoulder_pan / shoulder_lift の damping だけが
            // 400（ステップ応答の調整で 100 から上げた値）。コード既定も同じにする。
            // stiffness は shoulder_lift だけが 40000（2026-12-07 に型式既定へ
            // 採用）。
            var joints = SO101DriveConfig.CreateDefaultJoints();
            foreach (var joint in joints)
            {
                float expected = (joint.jointName == "shoulder_pan" || joint.jointName == "shoulder_lift")
                    ? 400f : 100f;
                Assert.AreEqual(expected, joint.damping, Tol, joint.jointName);
                float expectedStiffness = joint.jointName == "shoulder_lift" ? 40000f : 10000f;
                Assert.AreEqual(expectedStiffness, joint.stiffness, Tol, joint.jointName);
                Assert.AreEqual(10f, joint.forceLimit, Tol, joint.jointName);
            }
        }

        // ---------- 補助 ----------

        static GameObject NewLoaderGameObject(out SO101ProfileLoader loader)
        {
            var go = new GameObject("loader-test");
            go.SetActive(false);   // Awake を走らせない
            loader = go.AddComponent<SO101ProfileLoader>();
            return go;
        }

        static Dictionary<string, object> ParametersOf(Dictionary<string, object> root)
        {
            var node = (Dictionary<string, object>)root["/**"];
            return (Dictionary<string, object>)node["ros__parameters"];
        }

        static void AssertDrivesMatchCodeDefaults(SO101ResolvedProfile resolved)
        {
            foreach (var joint in SO101DriveConfig.CreateDefaultJoints())
            {
                var d = resolved.Drives[joint.jointName];
                Assert.AreEqual(joint.stiffness, d.Stiffness, Tol, joint.jointName);
                Assert.AreEqual(joint.damping, d.Damping, Tol, joint.jointName);
                Assert.AreEqual(joint.forceLimit, d.ForceLimitNm, Tol, joint.jointName);
                Assert.AreEqual(joint.jointFriction, d.JointFriction, Tol, joint.jointName);
                Assert.AreEqual(joint.angularDamping, d.AngularDamping, Tol, joint.jointName);
                Assert.AreEqual(joint.sign, d.Sign, joint.jointName);
            }
        }
    }
}
