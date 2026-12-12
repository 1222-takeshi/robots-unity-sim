// SO-101 の URDF 取り込み（S1予備）を確かめるエディタスクリプト。メニュー Robots/SO101/... と batchmode（-executeMethod）の両方から呼べる。
//   Robots.SO101.Editor.SO101ImportTools.Check       : Prefab を URDF と突き合わせ、生成物の容量（10 MB／100 MB）を測る（読むだけ。結果は <repo>/eval/so101_s1_import_check.txt）
//   Robots.SO101.Editor.SO101ImportTools.Fixup       : base_link を Immovable に、質量 1e-6 kg 未満のリンクを 1e-3 kg にして Prefab を保存（何度実行しても同じ）
//   Robots.SO101.Editor.SO101ImportTools.ImportBatch : GUI の代わりに batchmode で取り込む予備（Axis=Y, Mesh Decomposer=Unity）。Prefab が既にあれば何もしない
// batchmode の例（Unity を閉じてから。<UNITY> は Unity 6 の実行ファイル）:
//   <UNITY> -batchmode -nographics -projectPath ~/workspace/robots-unity-sim/unity -executeMethod Robots.SO101.Editor.SO101ImportTools.Check -logFile /tmp/so101_check.log -quit
// 終了コード: 0 = PASS、1 = FAIL。ログでは "[SO101]" で始まる行を見る。
// asmdef は URDF Importer（0.5.0 以上）が入っているときだけコンパイルされる（defineConstraints）。コンパイルエラーで困ったら、このフォルダ名を Editor~ に変えると Unity は読まない。
// 注意（未検証）: Unity 6000.0 と URDF Importer v0.5.2（90f353e435）のソースに基づいて書いた。Mac の実機ではまだ動かしていない。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Xml;
using Unity.Robotics.UrdfImporter;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.SO101.Editor
{
    public static class SO101ImportTools
    {
        public const string UrdfPath = "Assets/Robots/SO101/Urdf/so101_new_calib.urdf";
        public const string MeshDir = "Assets/Robots/SO101/Urdf/meshes";
        public const string PrefabPath = "Assets/Robots/SO101/Prefabs/so101_new_calib.prefab";
        public const string ScenePath = "Assets/Robots/SO101/Scenes/SO101_Import.unity";
        const double LimitTolDeg = 0.1;     // 関節の可動範囲（度）の許容差
        const double PosTolM = 0.001;       // ゼロ姿勢でのリンク位置の許容差（1 mm）
        const double MassTolRel = 0.01;     // 総質量の許容差（1%）
        const float TinyMass = 1e-6f;       // これ未満の質量は PhysX で不安定になりやすい（gripper_frame_link は URDF で 1e-9）
        const float FixedMass = 1e-3f;      // Fixup で置き換える質量（1 g。総質量 0.632 kg に対して 0.2%）
        static readonly string[] ExpectedRevolute = { "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper" };

        // ---------------- URDF の読み取り ----------------
        class UJoint { public string name, type, parent, child; public double[] xyz = new double[3], rpy = new double[3]; public double lower, upper; public bool hasLimit; }
        class UModel { public string name; public List<string> links = new List<string>(); public List<UJoint> joints = new List<UJoint>(); public double mass; public int visualMeshes, collisionMeshes; }

        static double[] Vec(string s)
        {
            var v = new double[3];
            if (string.IsNullOrEmpty(s)) return v;
            var p = s.Split(new[] { ' ', '\t', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            for (int i = 0; i < 3 && i < p.Length; i++) v[i] = double.Parse(p[i], CultureInfo.InvariantCulture);
            return v;
        }

        static Dictionary<string, double> ReadLinkMasses(string path)
        {
            var d = new Dictionary<string, double>();
            var doc = new XmlDocument(); doc.Load(path);
            foreach (XmlElement l in doc.DocumentElement.SelectNodes("link"))
                if (l.SelectSingleNode("inertial/mass") is XmlElement m) d[l.GetAttribute("name")] = double.Parse(m.GetAttribute("value"), CultureInfo.InvariantCulture);
            return d;
        }

        static UModel ReadUrdf(string path)
        {
            var doc = new XmlDocument();
            doc.Load(path);
            var m = new UModel { name = doc.DocumentElement.GetAttribute("name") };
            foreach (XmlElement l in doc.DocumentElement.SelectNodes("link"))
            {
                m.links.Add(l.GetAttribute("name"));
                var mass = l.SelectSingleNode("inertial/mass") as XmlElement;
                if (mass != null) m.mass += double.Parse(mass.GetAttribute("value"), CultureInfo.InvariantCulture);
                m.visualMeshes += l.SelectNodes("visual/geometry/mesh").Count;
                m.collisionMeshes += l.SelectNodes("collision/geometry/mesh").Count;
            }
            foreach (XmlElement j in doc.DocumentElement.SelectNodes("joint"))
            {
                var u = new UJoint { name = j.GetAttribute("name"), type = j.GetAttribute("type") };
                u.parent = ((XmlElement)j.SelectSingleNode("parent")).GetAttribute("link");
                u.child = ((XmlElement)j.SelectSingleNode("child")).GetAttribute("link");
                var o = j.SelectSingleNode("origin") as XmlElement;
                if (o != null) { u.xyz = Vec(o.GetAttribute("xyz")); u.rpy = Vec(o.GetAttribute("rpy")); }
                var lim = j.SelectSingleNode("limit") as XmlElement;
                if (lim != null && lim.HasAttribute("lower") && lim.HasAttribute("upper"))
                {
                    u.hasLimit = true;
                    u.lower = double.Parse(lim.GetAttribute("lower"), CultureInfo.InvariantCulture);
                    u.upper = double.Parse(lim.GetAttribute("upper"), CultureInfo.InvariantCulture);
                }
                m.joints.Add(u);
            }
            return m;
        }

        // ROS の同次変換（rpy は固定軸 X→Y→Z、R = Rz(y) Ry(p) Rx(r)）
        static double[,] Tf(double[] xyz, double[] rpy)
        {
            double cr = Math.Cos(rpy[0]), sr = Math.Sin(rpy[0]), cp = Math.Cos(rpy[1]), sp = Math.Sin(rpy[1]), cy = Math.Cos(rpy[2]), sy = Math.Sin(rpy[2]);
            return new double[,] {
                { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0] },
                { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1] },
                { -sp,     cp * sr,                cp * cr,                xyz[2] },
                { 0, 0, 0, 1 } };
        }
        static double[,] Mul(double[,] a, double[,] b)
        {
            var r = new double[4, 4];
            for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { double s = 0; for (int k = 0; k < 4; k++) s += a[i, k] * b[k, j]; r[i, j] = s; }
            return r;
        }
        // ゼロ姿勢での各リンクの位置（ROS の座標、ルートリンク基準）
        static Dictionary<string, double[]> ZeroPoseFk(UModel m)
        {
            var children = new HashSet<string>(m.joints.Select(j => j.child));
            var root = m.links.First(l => !children.Contains(l));
            var w = new Dictionary<string, double[,]> { { root, Tf(new double[3], new double[3]) } };
            bool progress = true;
            while (progress)
            {
                progress = false;
                foreach (var j in m.joints)
                    if (w.ContainsKey(j.parent) && !w.ContainsKey(j.child)) { w[j.child] = Mul(w[j.parent], Tf(j.xyz, j.rpy)); progress = true; }
            }
            return w.ToDictionary(kv => kv.Key, kv => new[] { kv.Value[0, 3], kv.Value[1, 3], kv.Value[2, 3] });
        }
        // URDF Importer の Ros2Unity と同じ変換: Unity (x, y, z) = ROS (-y, z, x)
        static Vector3 Ros2Unity(double[] p) { return new Vector3((float)-p[1], (float)p[2], (float)p[0]); }

        // ---------------- 結果の記録 ----------------
        class Report
        {
            public readonly StringBuilder sb = new StringBuilder();
            public int pass, fail, warn;
            public void Ok(string s) { pass++; Line("PASS", s); }
            public void Ng(string s) { fail++; Line("FAIL", s); }
            public void Warn(string s) { warn++; Line("WARN", s); }
            public void Info(string s) { Line("INFO", s); }
            public void Check(bool cond, string s) { if (cond) Ok(s); else Ng(s); }
            void Line(string tag, string s) { var l = $"[SO101] {tag} {s}"; sb.AppendLine(l); if (tag == "FAIL") Debug.LogWarning(l); else Debug.Log(l); }
        }

        // articulation のルート（base_link）。ルートの GameObject の直下にある ArticulationBody、なければ最初の ArticulationBody
        static ArticulationBody RootBody(GameObject root)
        {
            var bodies = root.GetComponentsInChildren<ArticulationBody>(true);
            return bodies.FirstOrDefault(b => b.transform.parent == root.transform) ?? bodies.FirstOrDefault();
        }

        static string RepoRoot() { return Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..")); }

        static void Finish(Report r, string what)
        {
            var summary = $"{what}: {(r.fail == 0 ? "PASS" : "FAIL")}（PASS {r.pass} / FAIL {r.fail} / WARN {r.warn}）";
            r.sb.AppendLine("[SO101] " + summary);
            Debug.Log("[SO101] " + summary);
            try
            {
                var dir = Path.Combine(RepoRoot(), "eval");
                Directory.CreateDirectory(dir);
                var file = Path.Combine(dir, "so101_s1_import_check.txt");
                File.WriteAllText(file, $"# {DateTime.Now:yyyy-MM-dd HH:mm:ss zzz} Unity {Application.unityVersion}\n" + r.sb);
                Debug.Log("[SO101] 結果ファイル: " + file);
            }
            catch (Exception e) { Debug.LogWarning("[SO101] 結果ファイルを書けません: " + e.Message); }
            if (Application.isBatchMode) EditorApplication.Exit(r.fail == 0 ? 0 : 1);
        }

        // ---------------- Check（読むだけ） ----------------
        [MenuItem("Robots/SO101/1. Check import (read-only)")]
        public static void Check()
        {
            var r = new Report();
            RunChecks(r);
            Finish(r, "SO101 import check");
        }

        // Unity と importer が作るファイル（.prefab、.asset、Materials/*.mat、.unity）の容量。コミットしてよいかの判定に使う。
        // 1 ファイル 10 MB 超か合計 100 MB 超ならコミットしない（.gitignore に入れて、ImportBatch で作り直す運用。plan.md 10 章）
        const long FileLimit = 10L * 1024 * 1024, TotalLimit = 100L * 1024 * 1024;
        static readonly string[] GeneratedExt = { ".prefab", ".asset", ".mat", ".unity" };
        static void CheckGeneratedSize(Report r)
        {
            const string root = "Assets/Robots/SO101";
            var files = Directory.GetFiles(root, "*", SearchOption.AllDirectories)
                .Where(f => GeneratedExt.Contains(Path.GetExtension(f).ToLowerInvariant())).ToList();
            long total = 0; var big = new List<string>();
            foreach (var f in files)
            {
                var len = new FileInfo(f).Length; total += len;
                if (len > FileLimit) big.Add($"{f.Replace('\\', '/')} {len / 1048576.0:F1} MB");
            }
            var largest = files.OrderByDescending(f => new FileInfo(f).Length).FirstOrDefault();
            var msg = string.Format(CultureInfo.InvariantCulture, "生成物の容量: {0} 個、合計 {1:F1} MB（上限 100 MB）、最大 {2}",
                files.Count, total / 1048576.0, largest == null ? "なし" : $"{Path.GetFileName(largest)} {new FileInfo(largest).Length / 1048576.0:F1} MB（上限 10 MB）");
            if (big.Count == 0 && total <= TotalLimit) r.Ok(msg + " → コミットしてよい");
            else
            {
                r.Ng(msg + " → コミットしない（.gitignore に入れ、Robots/SO101/9. Import で作り直す運用）");
                foreach (var b in big) r.Info("10 MB 超: " + b);
            }
        }

        static void RunChecks(Report r)
        {
            if (!File.Exists(UrdfPath)) { r.Ng($"URDF がありません: {UrdfPath}（so101_stage1.sh を先に）"); return; }
            var m = ReadUrdf(UrdfPath);
            var revolute = m.joints.Where(j => j.type == "revolute").ToList();
            r.Check(revolute.Count == 6 && ExpectedRevolute.All(n => revolute.Any(j => j.name == n)),
                $"URDF の revolute 関節 = {revolute.Count}（{string.Join(", ", revolute.Select(j => j.name))}）");

            // 入力設定（FR-F1-8）
            var ps = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/ProjectSettings.asset").FirstOrDefault();
            var aih = ps != null ? new SerializedObject(ps).FindProperty("activeInputHandler") : null;
            if (aih == null) r.Warn("activeInputHandler を読めません");
            else if (aih.intValue == 2) r.Ok("Active Input Handling = Both（2）");
            else r.Warn($"Active Input Handling = {aih.intValue}（2 = Both が前提。importer の Controller が旧 Input API を使う）");

            // STL から作られたメッシュ（importer が meshes/ に <名前>.prefab と <名前>_<n>.asset を作る）
            var stls = Directory.GetFiles(MeshDir, "*.stl");
            var meshPrefabs = stls.Count(s => File.Exists(Path.ChangeExtension(s, ".prefab")));
            r.Check(stls.Length == 13 && meshPrefabs == 13, $"STL {stls.Length} 個、メッシュ Prefab {meshPrefabs} 個（どちらも 13）");
            CheckGeneratedSize(r);

            if (!File.Exists(PrefabPath)) { r.Ng($"Prefab がありません: {PrefabPath}"); return; }
            var root = PrefabUtility.LoadPrefabContents(PrefabPath);
            try { CheckPrefab(r, m, root); }
            finally { PrefabUtility.UnloadPrefabContents(root); }
        }

        static void CheckPrefab(Report r, UModel m, GameObject root)
        {
            r.Ok($"Prefab を読めた: {PrefabPath}（ルート {root.name}）");
            var robot = root.GetComponent<UrdfRobot>();
            if (robot == null) { r.Ng("ルートに UrdfRobot がありません（URDF Importer で取り込んだ Prefab ではない？）"); return; }
            r.Check(robot.chosenAxis == ImportSettings.axisType.yAxis, $"Axis Type = {robot.chosenAxis}（STL は読み込み時に ROS→Unity 変換されるので Y Axis。Axis の取り違えはこのチェックで見る）");

            // リンクと ArticulationBody
            var bodies = root.GetComponentsInChildren<ArticulationBody>(true);
            var byName = new Dictionary<string, Transform>();
            foreach (var t in root.GetComponentsInChildren<Transform>(true)) if (m.links.Contains(t.name) && !byName.ContainsKey(t.name)) byName[t.name] = t;
            r.Check(byName.Count == m.links.Count, $"リンク {byName.Count}/{m.links.Count} 個が見つかる");
            r.Check(bodies.Length == m.links.Count, $"ArticulationBody {bodies.Length} 個（リンク数 {m.links.Count} と同じ）");
            var rootBody = RootBody(root);
            if (rootBody != null)
                r.Check(rootBody.immovable, $"{rootBody.name} の Immovable = {rootBody.immovable}（false だと Play で倒れる。Robots/SO101/2. Fixup で直す）");

            // 関節の種類と可動範囲（URDF は rad、ArticulationDrive は度）
            var ujoints = root.GetComponentsInChildren<UrdfJoint>(true);
            foreach (var j in m.joints)
            {
                var uj = ujoints.FirstOrDefault(x => x.jointName == j.name);
                var ab = uj != null ? uj.GetComponent<ArticulationBody>() : (byName.ContainsKey(j.child) ? byName[j.child].GetComponent<ArticulationBody>() : null);
                if (ab == null) { r.Ng($"関節 {j.name}: 対応する ArticulationBody がありません"); continue; }
                if (j.type == "fixed") { r.Check(ab.jointType == ArticulationJointType.FixedJoint, $"関節 {j.name}: fixed → {ab.jointType}"); continue; }
                if (j.type != "revolute") { r.Warn($"関節 {j.name}: 想定外の種類 {j.type}"); continue; }
                var d = ab.xDrive;
                double lo = j.lower * Mathf.Rad2Deg, hi = j.upper * Mathf.Rad2Deg;
                bool okType = ab.jointType == ArticulationJointType.RevoluteJoint && ab.twistLock == ArticulationDofLock.LimitedMotion;
                bool okLim = Math.Abs(d.lowerLimit - lo) <= LimitTolDeg && Math.Abs(d.upperLimit - hi) <= LimitTolDeg;
                r.Check(okType && okLim, string.Format(CultureInfo.InvariantCulture,
                    "関節 {0}: {1}/{2}、範囲 {3:F2}〜{4:F2}° （URDF {5:F2}〜{6:F2}°、許容 ±{7}°）、forceLimit {8}、stiffness {9}、damping {10}",
                    j.name, ab.jointType, ab.twistLock, d.lowerLimit, d.upperLimit, lo, hi, LimitTolDeg, d.forceLimit, d.stiffness, d.damping));
            }
            var foundNames = ujoints.Select(x => x.jointName).Where(n => !string.IsNullOrEmpty(n)).ToList();
            var missing = ExpectedRevolute.Where(n => !foundNames.Contains(n)).ToList();
            r.Check(missing.Count == 0, missing.Count == 0 ? "UrdfJoint の名前が URDF の 6 関節と一致" : "UrdfJoint に無い関節名: " + string.Join(", ", missing));

            // ゼロ姿勢での位置（関節の原点・親子の付け間違いを見つける）。Axis Type は見た目のメッシュの向きだけを変え、
            // リンクの位置は変えないので、Axis の取り違えはここでは見つからない（上の chosenAxis のチェックで見る）
            var fk = ZeroPoseFk(m);
            double worst = 0; string worstName = "";
            foreach (var kv in fk)
            {
                if (!byName.ContainsKey(kv.Key)) continue;
                var p = root.transform.InverseTransformPoint(byName[kv.Key].position);
                var e = (double)(p - Ros2Unity(kv.Value)).magnitude;
                if (e > worst) { worst = e; worstName = kv.Key; }
            }
            r.Check(worst <= PosTolM, string.Format(CultureInfo.InvariantCulture, "ゼロ姿勢のリンク位置が URDF の順運動学と一致（最大誤差 {0:F4} m @ {1}、許容 {2} m）", worst, worstName, PosTolM));
            var tip = byName.ContainsKey("gripper_frame_link") ? root.transform.InverseTransformPoint(byName["gripper_frame_link"].position) : Vector3.zero;
            r.Info(string.Format(CultureInfo.InvariantCulture, "gripper_frame_link の位置 (Unity) = ({0:F4}, {1:F4}, {2:F4})  目安 (0.0000, 0.2265, 0.3914)", tip.x, tip.y, tip.z));

            // 質量
            var urdfMass = ReadLinkMasses(UrdfPath);
            foreach (var b in bodies)
                r.Info(string.Format(CultureInfo.InvariantCulture, "質量 {0} = {1:G4} kg（URDF {2}）", b.name, b.mass,
                    urdfMass.ContainsKey(b.name) ? urdfMass[b.name].ToString("G4", CultureInfo.InvariantCulture) + " kg" : "なし"));
            foreach (var b in bodies.Where(b => b.mass < TinyMass))
                r.Warn(string.Format(CultureInfo.InvariantCulture, "質量が極端に小さいリンク: {0} = {1:G3} kg（{2:G3} kg 未満。Robots/SO101/2. Fixup で {3:G3} kg にする）", b.name, b.mass, TinyMass, FixedMass));
            var mass = bodies.Sum(b => (double)b.mass);
            r.Check(m.mass <= 0 || Math.Abs(mass - m.mass) <= m.mass * MassTolRel, string.Format(CultureInfo.InvariantCulture, "総質量 {0:F3} kg（URDF {1:F3} kg）", mass, m.mass));

            // 見た目と当たり判定のメッシュ
            var visualFilters = root.GetComponentsInChildren<UrdfVisuals>(true).SelectMany(v => v.GetComponentsInChildren<MeshFilter>(true)).ToList();
            var colliders = root.GetComponentsInChildren<UrdfCollisions>(true).SelectMany(c => c.GetComponentsInChildren<MeshCollider>(true)).ToList();
            int nullVis = visualFilters.Count(f => f.sharedMesh == null), nullCol = colliders.Count(c => c.sharedMesh == null);
            r.Check(visualFilters.Count >= m.visualMeshes && nullVis == 0, $"見た目のメッシュ {visualFilters.Count} 個（URDF {m.visualMeshes} 個以上）、欠け {nullVis}");
            r.Check(colliders.Count >= m.collisionMeshes && nullCol == 0, $"当たり判定 {colliders.Count} 個（URDF {m.collisionMeshes} 個以上）、欠け {nullCol}");
            r.Check(colliders.All(c => c.convex), "当たり判定はすべて convex");
            // Mesh Decomposer = Unity なら、当たり判定は STL のメッシュをそのまま使う（VHACD なら別のメッシュが作られる）
            var visualPaths = new HashSet<string>(visualFilters.Where(f => f.sharedMesh != null).Select(f => AssetDatabase.GetAssetPath(f.sharedMesh)));
            var foreign = colliders.Where(c => c.sharedMesh != null && !visualPaths.Contains(AssetDatabase.GetAssetPath(c.sharedMesh))).ToList();
            r.Check(foreign.Count == 0, foreign.Count == 0 ? "Mesh Decomposer = Unity（当たり判定は STL のメッシュをそのまま使用）"
                                                         : $"当たり判定 {foreign.Count} 個が STL 以外のメッシュ（VHACD で取り込んだ可能性。例: {AssetDatabase.GetAssetPath(foreign[0].sharedMesh)}）");
            var ctrl = root.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
            r.Info(ctrl != null ? $"importer の Controller あり（enabled={ctrl.enabled}）。関節の指令は F の JointCommandSubscriber に置き換える予定（S4）" : "importer の Controller なし");
        }

        // ---------------- Fixup（base_link を固定） ----------------
        [MenuItem("Robots/SO101/2. Fixup prefab (base_link immovable, tiny mass)")]
        public static void Fixup()
        {
            var r = new Report();
            if (!File.Exists(PrefabPath)) { r.Ng($"Prefab がありません: {PrefabPath}"); Finish(r, "SO101 fixup"); return; }
            var root = PrefabUtility.LoadPrefabContents(PrefabPath);
            try
            {
                int changed = ApplyFixes(root, r);
                if (changed > 0) { PrefabUtility.SaveAsPrefabAsset(root, PrefabPath); r.Ok($"{changed} 件を変えて保存しました: {PrefabPath}"); }
                else r.Ok("変更なし（すでに直っている）");
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
            Finish(r, "SO101 fixup");
        }

        // base_link の固定と、極端に小さい質量の置き換え。変えた件数を返す（2 回目以降は 0）
        static int ApplyFixes(GameObject root, Report r)
        {
            int changed = 0;
            var rootBody = RootBody(root);
            if (rootBody == null) { r.Ng("ルートの ArticulationBody（base_link）が見つかりません"); return 0; }
            if (!rootBody.immovable) { rootBody.immovable = true; changed++; r.Info($"変更: {rootBody.name}.immovable false → true"); }
            foreach (var b in root.GetComponentsInChildren<ArticulationBody>(true))
            {
                if (b.mass >= TinyMass) continue;
                var old = b.mass;
                b.mass = FixedMass;
                changed++;
                r.Info(string.Format(CultureInfo.InvariantCulture, "変更: {0}.mass {1:G3} → {2:G3} kg", b.name, old, FixedMass));
            }
            return changed;
        }

        // ---------------- ImportBatch（GUI の予備。未検証） ----------------
        [MenuItem("Robots/SO101/9. Import with batch settings (fallback)")]
        public static void ImportBatch()
        {
            var r = new Report();
            if (File.Exists(PrefabPath)) { r.Ok($"Prefab は既にあります（上書きしません）: {PrefabPath}"); RunChecks(r); Finish(r, "SO101 import(batch)"); return; }
            if (!File.Exists(UrdfPath)) { r.Ng($"URDF がありません: {UrdfPath}"); Finish(r, "SO101 import(batch)"); return; }
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
            var settings = new ImportSettings { chosenAxis = ImportSettings.axisType.yAxis, convexMethod = ImportSettings.convexDecomposer.unity };
            settings.OverwriteExistingPrefabs = false;
            GameObject robot = null;
            var it = UrdfRobotExtensions.Create(Path.GetFullPath(UrdfPath), settings, false);
            while (it.MoveNext()) if (it.Current != null) robot = it.Current;
            if (robot == null) { r.Ng("取り込みに失敗（Console を確認）"); Finish(r, "SO101 import(batch)"); return; }
            ApplyFixes(robot, r);
            Directory.CreateDirectory(Path.GetDirectoryName(PrefabPath));
            PrefabUtility.SaveAsPrefabAssetAndConnect(robot, PrefabPath, InteractionMode.AutomatedAction);
            if (!File.Exists(ScenePath)) { Directory.CreateDirectory(Path.GetDirectoryName(ScenePath)); EditorSceneManager.SaveScene(scene, ScenePath); }
            AssetDatabase.SaveAssets();
            r.Ok($"取り込んで保存しました: {PrefabPath}");
            RunChecks(r);
            Finish(r, "SO101 import(batch)");
        }
    }
}
