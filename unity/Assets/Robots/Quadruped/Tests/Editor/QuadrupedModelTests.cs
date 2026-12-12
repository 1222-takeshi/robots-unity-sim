// 生成済みモデル（プレハブ・設定アセット）の EditMode テスト。
// プレハブは Editor/QuadrupedModelBuilder が URDF から生成する。URDF を変えたら再生成してから通す。
using System.IO;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;
using Robots.Quadruped;

namespace Robots.Quadruped.Tests
{
    public class QuadrupedModelTests
    {
        // 生成物の置き場（Editor/QuadrupedModelBuilder の定数と同じ値）
        const string PrefabPath = "Assets/Robots/Quadruped/Prefabs/quadruped.prefab";
        const string ConfigPath = "Assets/Robots/Quadruped/Config/QuadrupedDriveConfig.asset";

        GameObject instance;

        [SetUp]
        public void SetUp()
        {
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
            Assert.IsNotNull(prefab, $"プレハブがありません: {PrefabPath}（QuadrupedModelBuilder で生成してください）");
            instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
            Assert.IsNotNull(instance);
            // EditMode では InstantiatePrefab で Awake が走らないため、初期化を明示的に呼ぶ。
            var robot = instance.GetComponentInChildren<QuadrupedRobot>();
            Assert.IsNotNull(robot, "QuadrupedRobot がプレハブにありません");
            robot.Initialize();
        }

        [TearDown]
        public void TearDown()
        {
            if (instance != null) Object.DestroyImmediate(instance);
        }

        [Test]
        public void PrefabHasAllJointsAsRevolute()
        {
            var robot = instance.GetComponentInChildren<QuadrupedRobot>();
            Assert.IsNotNull(robot, "QuadrupedRobot がプレハブにありません");
            Assert.IsNotNull(robot.Map, "Awake で対応表が作られていません");
            Assert.IsTrue(robot.Map.Complete, $"見つからない関節: {string.Join(", ", robot.Map.missing)}");
            for (int i = 0; i < QuadrupedJointMath.JointCount; i++)
                Assert.AreEqual(ArticulationJointType.RevoluteJoint, robot.Map.bodies[i].jointType, QuadrupedJointMath.JointName(i));
        }

        [Test]
        public void DriveSettingsMatchProfileDefaults()
        {
            var robot = instance.GetComponentInChildren<QuadrupedRobot>();
            var config = ScriptableObject.CreateInstance<QuadrupedDriveConfig>();
            config.joints = QuadrupedDriveConfig.CreateDefaultJoints();
            robot.Map.ApplyDrives(config);
            for (int i = 0; i < QuadrupedJointMath.JointCount; i++)
            {
                var d = robot.Map.bodies[i].xDrive;
                Assert.AreEqual(10000f, d.stiffness, 0.01f, QuadrupedJointMath.JointName(i));
                Assert.AreEqual(100f, d.damping, 0.01f, QuadrupedJointMath.JointName(i));
                Assert.AreEqual(0.18f, d.forceLimit, 0.0001f, QuadrupedJointMath.JointName(i));
                QuadrupedJointMath.DriveLimitsDeg(i, 1, out float lo, out float hi);
                Assert.AreEqual(lo, d.lowerLimit, 0.01f, QuadrupedJointMath.JointName(i));
                Assert.AreEqual(hi, d.upperLimit, 0.01f, QuadrupedJointMath.JointName(i));
            }
            Object.DestroyImmediate(config);
        }

        [Test]
        public void ConfigAssetMatchesProfileDefaults()
        {
            var config = AssetDatabase.LoadAssetAtPath<QuadrupedDriveConfig>(ConfigPath);
            Assert.IsNotNull(config, $"設定アセットがありません: {ConfigPath}");
            Assert.AreEqual(QuadrupedJointMath.JointCount, config.joints.Length);
            for (int i = 0; i < config.joints.Length; i++)
            {
                var j = config.joints[i];
                Assert.AreEqual(QuadrupedJointMath.JointName(i), j.jointName);
                Assert.AreEqual(QuadrupedJointMath.ChildLinks[i], j.childLink);
                Assert.AreEqual(10000f, j.stiffness, 0.01f, j.jointName);
                Assert.AreEqual(100f, j.damping, 0.01f, j.jointName);
                Assert.AreEqual(0.18f, j.forceLimit, 0.0001f, j.jointName);
                Assert.AreEqual(0.05f, j.jointFriction, 0.0001f, j.jointName);
                Assert.AreEqual(0.05f, j.angularDamping, 0.0001f, j.jointName);
                Assert.IsTrue(j.sign == 1 || j.sign == -1, j.jointName);
            }
        }

        [Test]
        public void ZeroPoseFootPositionsMatchUrdf()
        {
            // URDF のゼロ姿勢: foot_link は base_link から (±0.045, ±0.036, -0.160) [ROS]。
            // Unity 変換 (-y, z, x) では (∓0.036, -0.160, ±0.045)。プレハブの原点は base_link の原点。
            var expected = new System.Collections.Generic.Dictionary<string, Vector3>
            {
                { "fl_foot_link", new Vector3(-0.036f, -0.160f, 0.045f) },
                { "fr_foot_link", new Vector3(0.036f, -0.160f, 0.045f) },
                { "rl_foot_link", new Vector3(-0.036f, -0.160f, -0.045f) },
                { "rr_foot_link", new Vector3(0.036f, -0.160f, -0.045f) },
            };
            foreach (var kv in expected)
            {
                Transform found = null;
                foreach (var t in instance.GetComponentsInChildren<Transform>(true))
                    if (t.name == kv.Key) { found = t; break; }
                Assert.IsNotNull(found, $"{kv.Key} がプレハブにありません");
                var local = instance.transform.worldToLocalMatrix.MultiplyPoint3x4(found.position);
                Assert.AreEqual(kv.Value.x, local.x, 0.001f, $"{kv.Key}.x");
                Assert.AreEqual(kv.Value.y, local.y, 0.001f, $"{kv.Key}.y");
                Assert.AreEqual(kv.Value.z, local.z, 0.001f, $"{kv.Key}.z");
            }
        }

        [Test]
        public void InertiaMatchesUrdf()
        {
            // URDF の inertial を変換した値が ArticulationBody に入っているか。
            // base_link: mass 0.200、重心 (0, 0, -0.017) [ROS] -> (0, -0.017, 0)、
            // 慣性 (Ixx, Iyy, Izz) = (0.00012067, 0.00024353, 0.00032567) -> (Iyy, Izz, Ixx)。
            // fl_upper_link: mass 0.028、重心 (0, 0.01, -0.025) [ROS] -> 変換 (-0.01, -0.025, 0) を
            // アンカーの軸合わせ F（+Y 周り 180 度）の逆で戻して (0.01, -0.025, 0)。
            ArticulationBody FindBody(string linkName)
            {
                foreach (var ab in instance.GetComponentsInChildren<ArticulationBody>(true))
                    if (ab.name == linkName) return ab;
                return null;
            }
            var baseBody = FindBody("base_link");
            Assert.IsNotNull(baseBody);
            Assert.AreEqual(0.200f, baseBody.mass, 1e-6f);
            Assert.AreEqual(0f, baseBody.centerOfMass.x, 1e-5f);
            Assert.AreEqual(-0.017f, baseBody.centerOfMass.y, 1e-5f);
            Assert.AreEqual(0f, baseBody.centerOfMass.z, 1e-5f);
            Assert.AreEqual(0.00024353f, baseBody.inertiaTensor.x, 1e-8f);
            Assert.AreEqual(0.00032567f, baseBody.inertiaTensor.y, 1e-8f);
            Assert.AreEqual(0.00012067f, baseBody.inertiaTensor.z, 1e-8f);

            var upper = FindBody("fl_upper_link");
            Assert.IsNotNull(upper);
            Assert.AreEqual(0.028f, upper.mass, 1e-6f);
            Assert.AreEqual(0.01f, upper.centerOfMass.x, 1e-5f);
            Assert.AreEqual(-0.025f, upper.centerOfMass.y, 1e-5f);
            Assert.AreEqual(0f, upper.centerOfMass.z, 1e-5f);
            Assert.AreEqual(1.076e-5f, upper.inertiaTensor.x, 1e-8f);
            Assert.AreEqual(6.6e-7f, upper.inertiaTensor.y, 1e-8f);
            Assert.AreEqual(1.022e-5f, upper.inertiaTensor.z, 1e-8f);
            var q = upper.inertiaTensorRotation;
            Assert.AreEqual(0f, q.x, 1e-4f);
            Assert.AreEqual(1f, Mathf.Abs(q.y), 1e-4f); // F の逆 = +Y 周り 180 度
            Assert.AreEqual(0f, q.z, 1e-4f);
        }

        [Test]
        public void UrdfJointTableAgreesWithCode()
        {
            // リポジトリの URDF を直接読み、関節表（QuadrupedJointMath）と一致するか確かめる。
            string urdfPath = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..",
                "ros2_ws", "src", "quadruped_description", "urdf", "quadruped.urdf"));
            Assert.IsTrue(File.Exists(urdfPath), $"URDF がありません: {urdfPath}");
            var doc = System.Xml.Linq.XDocument.Load(urdfPath);
            int seen = 0;
            foreach (var j in doc.Root.Elements("joint"))
            {
                if ((string)j.Attribute("type") != "revolute") continue;
                Assert.AreEqual(QuadrupedJointMath.JointName(seen), (string)j.Attribute("name"), $"関節 {seen}");
                Assert.AreEqual(QuadrupedJointMath.ChildLinks[seen], j.Element("child")?.Attribute("link")?.Value, $"子リンク {seen}");
                double lower = double.Parse(j.Element("limit").Attribute("lower").Value, System.Globalization.CultureInfo.InvariantCulture);
                double upper = double.Parse(j.Element("limit").Attribute("upper").Value, System.Globalization.CultureInfo.InvariantCulture);
                Assert.AreEqual(QuadrupedJointMath.LowerRad[seen], lower, 1e-9, $"lower {seen}");
                Assert.AreEqual(QuadrupedJointMath.UpperRad[seen], upper, 1e-9, $"upper {seen}");
                seen++;
            }
            Assert.AreEqual(QuadrupedJointMath.JointCount, seen);
        }
    }
}
