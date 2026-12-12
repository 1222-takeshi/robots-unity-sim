// URDF（ros2_ws/src/quadruped_description/urdf/quadruped.urdf）を正として、Unity 側のモデル
// （プレハブとシーン）を生成する。URDF を差し替えれば別の機種のモデルが同じ仕組みで作れる
// （関節表 QuadrupedJointMath と URDF が食い違う場合は、黙って進めずエラーで止める）。
//
// 変換: ROS → Unity の座標変換は (x, y, z) -> (-y, z, x)（URDF Importer と同じ）。
// ArticulationBody の回転軸はアンカー座標系の +X なので、関節軸が +X を向くよう
// アンカーに F（軸合わせの回転）を掛け、リンク内の形状・衝突・重心の置き場は F の逆で戻して
// URDF のリンク座標系と一致させる。ドライブの回転の符号は駆動確認
// （Editor/QuadrupedDriveCheck、結果は eval/quadruped_q7_drive_check.txt）で実測して確かめ、
// QuadrupedDriveConfig の sign に入れる。形状は box のみ対応し、それ以外は例外で止める。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;

namespace Robots.Quadruped.Editor
{
    public static class QuadrupedModelBuilder
    {
        public const string PrefabPath = "Assets/Robots/Quadruped/Prefabs/quadruped.prefab";
        public const string ScenePath = "Assets/Robots/Quadruped/Scenes/Quadruped.unity";
        public const string ConfigPath = "Assets/Robots/Quadruped/Config/QuadrupedDriveConfig.asset";
        const string MaterialDir = "Assets/Robots/Quadruped/Materials";

        class Geom
        {
            public Vector3 originRos, rpyRos, sizeRos;
            public string material;
        }

        class UrdfLink
        {
            public string name;
            public bool hasInertial;
            public float mass;
            public Vector3 comRos, inertiaDiagRos;
            public readonly List<Geom> visuals = new List<Geom>();
            public readonly List<Geom> collisions = new List<Geom>();
        }

        class UrdfJoint
        {
            public string name, type, parent, child;
            public Vector3 xyzRos, rpyRos, axisRos = Vector3.up;
            public double lower, upper;
        }

        [MenuItem("Robots/Quadruped/Rebuild Model")]
        public static void BuildMenu()
        {
            if (Build()) Debug.Log("[Quadruped] モデルを生成しました");
        }

        public static void BuildBatch()
        {
            bool ok = false;
            try { ok = Build(); }
            catch (Exception e) { Debug.LogError($"[Quadruped] 生成に失敗しました: {e}"); }
            EditorApplication.Exit(ok ? 0 : 1);
        }

        public static bool Build()
        {
            string urdfPath = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..",
                "ros2_ws", "src", "quadruped_description", "urdf", "quadruped.urdf"));
            if (!File.Exists(urdfPath)) { Debug.LogError($"[Quadruped] URDF がありません: {urdfPath}"); return false; }
            var doc = XDocument.Load(urdfPath);
            var robotEl = doc.Root;
            string robotName = (string)robotEl.Attribute("name") ?? "quadruped";
            var links = robotEl.Elements("link").Select(ParseLink).ToDictionary(l => l.name);
            var joints = robotEl.Elements("joint").Select(ParseJoint).ToList();

            // 関節表（QuadrupedJointMath）と URDF の一致を確かめる。食い違えばコード側を直すのが先。
            var revolutes = joints.Where(j => j.type == "revolute").ToList();
            if (revolutes.Count != QuadrupedJointMath.JointCount)
            { Debug.LogError($"[Quadruped] URDF の revolute 関節が {revolutes.Count} 個で、関節表の {QuadrupedJointMath.JointCount} 個と合いません"); return false; }
            for (int i = 0; i < revolutes.Count; i++)
            {
                var j = revolutes[i];
                if (j.name != QuadrupedJointMath.JointName(i) || j.child != QuadrupedJointMath.ChildLinks[i]
                    || Math.Abs(j.lower - QuadrupedJointMath.LowerRad[i]) > 1e-4
                    || Math.Abs(j.upper - QuadrupedJointMath.UpperRad[i]) > 1e-4)
                { Debug.LogError($"[Quadruped] 関節表と URDF が食い違います: index {i} URDF=({j.name}, {j.child}, [{j.lower}, {j.upper}])"); return false; }
            }

            EnsureFolder("Assets/Robots/Quadruped/Config");
            EnsureFolder("Assets/Robots/Quadruped/Prefabs");
            EnsureFolder("Assets/Robots/Quadruped/Scenes");
            EnsureFolder(MaterialDir);

            var materials = new Dictionary<string, Material>();
            foreach (var m in robotEl.Elements("material"))
            {
                string name = (string)m.Attribute("name");
                var rgba = ParseVec4(m.Element("color")?.Attribute("rgba")?.Value, new Vector4(0.7f, 0.7f, 0.7f, 1f));
                materials[name] = LoadOrCreateMaterial(name, new Color(rgba.x, rgba.y, rgba.z, rgba.w));
            }
            var fallbackMat = LoadOrCreateMaterial("fallback", new Color(0.7f, 0.7f, 0.7f));

            var config = AssetDatabase.LoadAssetAtPath<QuadrupedDriveConfig>(ConfigPath);
            if (config == null)
            {
                config = ScriptableObject.CreateInstance<QuadrupedDriveConfig>();
                config.joints = QuadrupedDriveConfig.CreateDefaultJoints();
                AssetDatabase.CreateAsset(config, ConfigPath);
            }

            var childOf = joints.GroupBy(j => j.child).ToDictionary(g => g.Key, g => g.First());
            var rootLink = links.Values.First(l => !childOf.ContainsKey(l.name));
            var root = new GameObject(robotName);
            try
            {
                var robot = root.AddComponent<QuadrupedRobot>();
                robot.driveConfig = config;
                root.AddComponent<QuadrupedJointCommandSubscriber>();
                root.AddComponent<QuadrupedJointStatePublisher>();
                BuildLink(rootLink, null, root.transform, links, joints, config, materials, fallbackMat);
                PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
            }
            finally { UnityEngine.Object.DestroyImmediate(root); }

            BuildScene(config);
            AssetDatabase.SaveAssets();
            AssetDatabase.Refresh();
            Debug.Log($"[Quadruped] 生成しました: {PrefabPath}, {ScenePath}");
            return true;
        }

        static void BuildLink(UrdfLink link, UrdfJoint fromJoint, Transform parent,
            Dictionary<string, UrdfLink> links, List<UrdfJoint> joints,
            QuadrupedDriveConfig config, Dictionary<string, Material> materials, Material fallbackMat)
        {
            var go = new GameObject(link.name);
            go.transform.SetParent(parent, false);
            Quaternion f = Quaternion.identity;
            if (fromJoint == null)
            {
                var ab = go.AddComponent<ArticulationBody>();
                ab.immovable = false;
                ApplyInertial(ab, link, Quaternion.identity);
            }
            else if (fromJoint.type == "revolute")
            {
                int index = QuadrupedJointMath.IndexOf(fromJoint.name);
                f = AxisAlign(ConvertDir(fromJoint.axisRos));
                var anchorPos = ConvertPos(fromJoint.xyzRos);
                var anchorRot = ConvertQuat(fromJoint.rpyRos) * f;
                go.transform.localPosition = anchorPos;
                go.transform.localRotation = anchorRot;
                var ab = go.AddComponent<ArticulationBody>();
                ab.jointType = ArticulationJointType.RevoluteJoint;
                ab.matchAnchors = false;
                ab.anchorPosition = anchorPos;
                ab.anchorRotation = anchorRot;
                ab.parentAnchorPosition = Vector3.zero;
                ab.parentAnchorRotation = Quaternion.identity;
                ApplyInertial(ab, link, f);
                var jd = config.Find(fromJoint.name);
                var d = ab.xDrive;
                d.driveType = config.driveType;
                d.stiffness = jd != null ? jd.stiffness : 10000f;
                d.damping = jd != null ? jd.damping : 100f;
                d.forceLimit = jd != null ? jd.forceLimit : 0.18f;
                QuadrupedJointMath.DriveLimitsDeg(index, config.Find(fromJoint.name)?.sign ?? 1, out d.lowerLimit, out d.upperLimit);
                d.target = 0f;
                ab.xDrive = d;
                if (jd != null) { ab.jointFriction = jd.jointFriction; ab.angularDamping = jd.angularDamping; }
            }
            else // fixed
            {
                go.transform.localPosition = ConvertPos(fromJoint.xyzRos);
                go.transform.localRotation = ConvertQuat(fromJoint.rpyRos);
                if (link.hasInertial || link.visuals.Count > 0 || link.collisions.Count > 0)
                {
                    var ab = go.AddComponent<ArticulationBody>();
                    ab.jointType = ArticulationJointType.FixedJoint;
                    ab.matchAnchors = false;
                    ab.anchorPosition = go.transform.localPosition;
                    ab.anchorRotation = go.transform.localRotation;
                    ab.parentAnchorPosition = Vector3.zero;
                    ab.parentAnchorRotation = Quaternion.identity;
                    ApplyInertial(ab, link, Quaternion.identity);
                }
            }
            var finv = Quaternion.Inverse(f);
            for (int i = 0; i < link.visuals.Count; i++)
                CreateGeomChild(go.transform, link.visuals[i], false, finv, materials, fallbackMat, i);
            for (int i = 0; i < link.collisions.Count; i++)
                CreateGeomChild(go.transform, link.collisions[i], true, finv, materials, fallbackMat, i);
            foreach (var j in joints.Where(j => j.parent == link.name))
                BuildLink(links[j.child], j, go.transform, links, joints, config, materials, fallbackMat);
        }

        static void ApplyInertial(ArticulationBody ab, UrdfLink link, Quaternion f)
        {
            if (!link.hasInertial) return;
            var finv = Quaternion.Inverse(f);
            ab.mass = link.mass;
            ab.centerOfMass = finv * ConvertPos(link.comRos);
            // 慣性テンソルは ROS 側の対角 (Ixx, Iyy, Izz) を変換して (Iyy, Izz, Ixx)。
            // 主軸の回転として f の逆を入れ、ドライブ側の座標系に合わせる。
            ab.inertiaTensor = new Vector3(link.inertiaDiagRos.y, link.inertiaDiagRos.z, link.inertiaDiagRos.x);
            ab.inertiaTensorRotation = finv;
        }

        static void CreateGeomChild(Transform parent, Geom g, bool isCollision, Quaternion finv,
            Dictionary<string, Material> materials, Material fallbackMat, int index)
        {
            var go = new GameObject((isCollision ? "collision" : "visual") + (index > 0 ? "_" + index : ""));
            go.transform.SetParent(parent, false);
            go.transform.localPosition = finv * ConvertPos(g.originRos);
            go.transform.localRotation = finv * ConvertQuat(g.rpyRos);
            if (isCollision)
            {
                var bc = go.AddComponent<BoxCollider>();
                bc.size = ConvertSize(g.sizeRos);
            }
            else
            {
                var mf = go.AddComponent<MeshFilter>();
                mf.sharedMesh = CubeMesh();
                var mr = go.AddComponent<MeshRenderer>();
                mr.sharedMaterial = g.material != null && materials.TryGetValue(g.material, out var m) ? m : fallbackMat;
                go.transform.localScale = ConvertSize(g.sizeRos);
            }
        }

        static Mesh s_CubeMesh;
        static Mesh CubeMesh()
        {
            if (s_CubeMesh != null) return s_CubeMesh;
            var tmp = GameObject.CreatePrimitive(PrimitiveType.Cube);
            s_CubeMesh = tmp.GetComponent<MeshFilter>().sharedMesh;
            UnityEngine.Object.DestroyImmediate(tmp);
            return s_CubeMesh;
        }

        static void BuildScene(QuadrupedDriveConfig config)
        {
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            var ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
            ground.name = "Ground";
            ground.transform.position = new Vector3(0, -0.05f, 0);
            ground.transform.localScale = new Vector3(12, 0.1f, 12);
            var groundMat = new Material(Shader.Find("Standard")) { color = new Color(0.55f, 0.55f, 0.58f) };
            ground.GetComponent<MeshRenderer>().sharedMaterial = groundMat;

            var lightGo = new GameObject("Directional Light");
            var light = lightGo.AddComponent<Light>();
            light.type = LightType.Directional;
            lightGo.transform.rotation = Quaternion.Euler(50, -30, 0);

            var camGo = new GameObject("Main Camera") { tag = "MainCamera" };
            camGo.AddComponent<Camera>();
            camGo.transform.position = new Vector3(-0.55f, 0.42f, 0.65f);
            camGo.transform.LookAt(new Vector3(0, 0.08f, 0));

            var rosGo = new GameObject("ROSConnection");
            rosGo.AddComponent<ROSConnection>();

            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
            var instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
            // ゼロ姿勢で足先（foot_link）が y=0 に触れる高さに置く。機種に依存しないよう、
            // 高さは生成したモデルの足先位置から求める（URDF の幾何が変われば追従する）。
            float minFootY = float.MaxValue;
            foreach (var t in instance.GetComponentsInChildren<Transform>(true))
                if (t.name.EndsWith("_foot_link"))
                    minFootY = Mathf.Min(minFootY, instance.transform.InverseTransformPoint(t.position).y);
            if (minFootY == float.MaxValue) throw new InvalidOperationException("foot_link が生成モデルにありません");
            instance.transform.position = new Vector3(0, -minFootY, 0);
            EditorSceneManager.SaveScene(scene, ScenePath);
        }

        static Material LoadOrCreateMaterial(string name, Color color)
        {
            string path = $"{MaterialDir}/{name}.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Standard"));
                AssetDatabase.CreateAsset(mat, path);
            }
            mat.color = color;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        static void EnsureFolder(string path)
        {
            var parts = path.Split('/');
            string cur = parts[0];
            for (int i = 1; i < parts.Length; i++)
            {
                string next = cur + "/" + parts[i];
                if (!AssetDatabase.IsValidFolder(next)) AssetDatabase.CreateFolder(cur, parts[i]);
                cur = next;
            }
        }

        // ---- URDF の読み取り ----

        static UrdfLink ParseLink(XElement el)
        {
            var link = new UrdfLink { name = (string)el.Attribute("name") };
            var inertial = el.Element("inertial");
            if (inertial != null)
            {
                link.hasInertial = true;
                link.mass = ParseFloat(inertial.Element("mass")?.Attribute("value")?.Value, 0f);
                link.comRos = ParseVec3(inertial.Element("origin")?.Attribute("xyz")?.Value);
                var inertia = inertial.Element("inertia");
                link.inertiaDiagRos = new Vector3(
                    ParseFloat(inertia?.Attribute("ixx")?.Value, 0f),
                    ParseFloat(inertia?.Attribute("iyy")?.Value, 0f),
                    ParseFloat(inertia?.Attribute("izz")?.Value, 0f));
            }
            foreach (var v in el.Elements("visual")) link.visuals.Add(ParseGeom(v));
            foreach (var c in el.Elements("collision")) link.collisions.Add(ParseGeom(c));
            return link;
        }

        static Geom ParseGeom(XElement el)
        {
            var box = el.Element("geometry")?.Element("box");
            if (box == null) throw new InvalidOperationException($"box 以外の形状は未対応です: {el}");
            return new Geom
            {
                originRos = ParseVec3(el.Element("origin")?.Attribute("xyz")?.Value),
                rpyRos = ParseVec3(el.Element("origin")?.Attribute("rpy")?.Value),
                sizeRos = ParseVec3(box.Attribute("size")?.Value),
                material = el.Element("material")?.Attribute("name")?.Value,
            };
        }

        static UrdfJoint ParseJoint(XElement el)
        {
            var limit = el.Element("limit");
            return new UrdfJoint
            {
                name = (string)el.Attribute("name"),
                type = (string)el.Attribute("type"),
                parent = el.Element("parent")?.Attribute("link")?.Value,
                child = el.Element("child")?.Attribute("link")?.Value,
                xyzRos = ParseVec3(el.Element("origin")?.Attribute("xyz")?.Value),
                rpyRos = ParseVec3(el.Element("origin")?.Attribute("rpy")?.Value),
                axisRos = ParseVec3(el.Element("axis")?.Attribute("xyz")?.Value, new Vector3(1, 0, 0)),
                lower = ParseDouble(limit?.Attribute("lower")?.Value),
                upper = ParseDouble(limit?.Attribute("upper")?.Value),
            };
        }

        static Vector3 ParseVec3(string s, Vector3 fallback = default)
        {
            if (string.IsNullOrWhiteSpace(s)) return fallback;
            var p = s.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if (p.Length != 3) return fallback;
            return new Vector3(ParseFloat(p[0], 0f), ParseFloat(p[1], 0f), ParseFloat(p[2], 0f));
        }

        static Vector4 ParseVec4(string s, Vector4 fallback)
        {
            if (string.IsNullOrWhiteSpace(s)) return fallback;
            var p = s.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if (p.Length != 4) return fallback;
            return new Vector4(ParseFloat(p[0], 0f), ParseFloat(p[1], 0f), ParseFloat(p[2], 0f), ParseFloat(p[3], 0f));
        }

        static float ParseFloat(string s, float fallback)
            => float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : fallback;

        static double ParseDouble(string s)
            => double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : 0.0;

        // ---- ROS → Unity の変換 ----

        // 位置・方向: (x, y, z)_ros -> (-y, z, x)_unity
        public static Vector3 ConvertPos(Vector3 v) => new Vector3(-v.y, v.z, v.x);
        public static Vector3 ConvertDir(Vector3 v) => ConvertPos(v);
        public static Vector3 ConvertSize(Vector3 v) => new Vector3(v.y, v.z, v.x);

        static readonly Matrix4x4 BasisP = new Matrix4x4(
            new Vector4(0, 0, 1, 0), new Vector4(-1, 0, 0, 0), new Vector4(0, 1, 0, 0), new Vector4(0, 0, 0, 1));

        /// <summary>rpy（ROS の ZYX 順）→ Unity の Quaternion。基底変換 P R P^T 経由で求める。</summary>
        public static Quaternion ConvertQuat(Vector3 rpyRos)
        {
            var qr = Quaternion.AngleAxis(Mathf.Rad2Deg * rpyRos.z, Vector3.forward)
                   * Quaternion.AngleAxis(Mathf.Rad2Deg * rpyRos.y, Vector3.up)
                   * Quaternion.AngleAxis(Mathf.Rad2Deg * rpyRos.x, Vector3.right);
            var ru = BasisP * Matrix4x4.Rotate(qr) * BasisP.transpose;
            return Quaternion.LookRotation(ru.GetColumn(2), ru.GetColumn(1));
        }

        /// <summary>アンカーの +X を関節軸の向きに合わせる回転 F。決定的に選ぶ（反対向きは +Y 周り 180°）。</summary>
        static Quaternion AxisAlign(Vector3 axisUnity)
        {
            float dot = Vector3.Dot(Vector3.right, axisUnity);
            if (dot > 0.999f) return Quaternion.identity;
            if (dot < -0.999f) return Quaternion.AngleAxis(180f, Vector3.up);
            return Quaternion.FromToRotation(Vector3.right, axisUnity);
        }
    }
}
