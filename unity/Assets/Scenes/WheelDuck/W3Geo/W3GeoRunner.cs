using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using Robots.SO101;
using UnityEngine;

namespace WheelDuck.W3Geo
{
    // SO-101 グリッパの掴み幾何の実測ランナー。
    // TCP（gripper_frame_link）座標系で、固定顎（wrist_roll_follower）と可動顎
    // （moving_jaw）のメッシュ頂点を測り、開閉量ごとの口の位置を求める。
    // あわせて base_link のアームルートに対する相対姿勢（Prefab 定数）も記録する。
    public sealed class W3GeoRunner : MonoBehaviour
    {
        static readonly float[] GripperSweep =
            { -0.174533f, 0f, 0.15f, 0.3f, 0.45f, 0.6f, 0.75f, 0.9f, 1.1f, 1.3f };

        SO101Arm _arm;
        SO101JointMap _map;
        Transform _tcp;
        Transform _gripperLink;
        Transform _baseLink;
        readonly List<MeshFilter> _fixedMeshes = new List<MeshFilter>();
        readonly List<MeshFilter> _movingMeshes = new List<MeshFilter>();
        readonly StringBuilder _json = new StringBuilder();
        string _outDir;
        Camera _cam;

        IEnumerator Start()
        {
            _outDir = Environment.GetEnvironmentVariable("W3_OUT");
            if (string.IsNullOrEmpty(_outDir))
                _outDir = Path.Combine(System.Environment.GetEnvironmentVariable("S2R_OUT_DIR") ?? Path.Combine(Path.GetTempPath(), "s2r"), "wheelduck-w3-geo");
            Directory.CreateDirectory(_outDir);

            _arm = FindFirstObjectByType<SO101Arm>();
            if (_arm == null) { Fail("SO101Arm not found"); yield break; }
            DisableRosComponents(_arm.gameObject);
            _map = _arm.Map;
            _tcp = FindByName(_arm.transform, "gripper_frame_link");
            _gripperLink = FindByName(_arm.transform, "gripper_link");
            _baseLink = FindByName(_arm.transform, "base_link");
            var jawLink = FindByName(_arm.transform, "moving_jaw_so101_v1_link");
            CollectMeshes(_gripperLink, "wrist_roll_follower", _fixedMeshes);
            CollectMeshes(jawLink, "moving_jaw", _movingMeshes);
            if (_tcp == null || _gripperLink == null || _baseLink == null || jawLink == null
                || _fixedMeshes.Count == 0 || _movingMeshes.Count == 0)
            {
                Fail($"parts missing: tcp={_tcp != null} grip={_gripperLink != null} base={_baseLink != null} jaw={jawLink != null} fixedMesh={_fixedMeshes.Count} movingMesh={_movingMeshes.Count}");
                yield break;
            }
            _cam = Camera.main;

            // 全関節ゼロでの TCP 位置（ROS 側 FK との照合用）と
            // base_link のアームルート相対姿勢を先に記録する。
            TeleportAll(0f, 0f, 0f, 0f, 0f, 0f);
            yield return Settle(12);
            var baseLocalPos = _arm.transform.InverseTransformPoint(_baseLink.position);
            var baseLocalRot = Quaternion.Inverse(_arm.transform.rotation) * _baseLink.rotation;
            var tcpInBase = _baseLink.InverseTransformPoint(_tcp.position);
            _json.Append("{\n");
            _json.Append($"\"base_link_in_arm_root\": {{\"pos\": {V(baseLocalPos)}, \"quat_xyzw\": [{baseLocalRot.x:F6}, {baseLocalRot.y:F6}, {baseLocalRot.z:F6}, {baseLocalRot.w:F6}]}},\n");
            _json.Append($"\"tcp_in_base_link_at_zero\": {V(tcpInBase)},\n");
            _json.Append($"\"base_link_world_forward_z\": {V(_baseLink.forward)},\n");
            _json.Append("\"sweep\": [");

            // グリッパ計測用の固定姿勢（前方・やや下向き）。
            bool first = true;
            foreach (var q in GripperSweep)
            {
                TeleportAll(0f, -0.5f, 0.9f, -0.4f, 0f, q);
                yield return Settle(12);
                var rec = Measure(q);
                if (!first) _json.Append(",");
                _json.Append("\n").Append(rec);
                first = false;
                if (Mathf.Abs(q + 0.174533f) < 1e-4f || Mathf.Abs(q) < 1e-6f || Mathf.Abs(q - 0.3f) < 1e-4f
                    || Mathf.Abs(q - 0.6f) < 1e-4f || Mathf.Abs(q - 0.9f) < 1e-4f)
                    DumpClouds(q);
                if (Mathf.Abs(q) < 1e-6f || Mathf.Abs(q - 0.9f) < 1e-6f)
                    CaptureCloseup(q);
            }
            _json.Append("\n]}\n");
            File.WriteAllText(Path.Combine(_outDir, "geo_results.json"), _json.ToString());
            File.WriteAllText(Path.Combine(_outDir, "geo_done.txt"), "done");
            Debug.Log("[W3Geo] done");
        }

        string Measure(float q)
        {
            var fixedVerts = CollectVertsTcp(_fixedMeshes);
            var movingVerts = CollectVertsTcp(_movingMeshes);
            var gripOriginTcp = _tcp.InverseTransformPoint(_gripperLink.position);
            var sb = new StringBuilder();
            sb.Append("{\"q\": ").Append(q.ToString("F6", CultureInfo.InvariantCulture));
            sb.Append(", \"gripper_link_origin_in_tcp\": ").Append(V(gripOriginTcp));
            sb.Append(", \"fixed_bbox\": ").Append(Bbox(fixedVerts));
            sb.Append(", \"moving_bbox\": ").Append(Bbox(movingVerts));

            // 顎の伸び方向: gripper_link 原点から TCP 原点へ向かう向き（TCP 系）。
            var dir = (-gripOriginTcp).normalized;
            float sMax = float.MinValue;
            foreach (var v in fixedVerts) sMax = Mathf.Max(sMax, Vector3.Dot(v, dir));
            foreach (var v in movingVerts) sMax = Mathf.Max(sMax, Vector3.Dot(v, dir));
            var tipFixed = TipSubset(fixedVerts, dir, sMax * 0.45f);
            var tipMoving = TipSubset(movingVerts, dir, sMax * 0.45f);
            sb.Append(", \"tip_extent_along_dir\": ").Append(sMax.ToString("F5", CultureInfo.InvariantCulture));
            sb.Append(", \"tip_fixed_count\": ").Append(tipFixed.Count);
            sb.Append(", \"tip_moving_count\": ").Append(tipMoving.Count);
            sb.Append(", \"tip_fixed_centroid\": ").Append(V(Centroid(tipFixed)));
            sb.Append(", \"tip_moving_centroid\": ").Append(V(Centroid(tipMoving)));
            var dsFixed = Downsample(tipFixed, 0.002f);
            var dsMoving = Downsample(tipMoving, 0.002f);
            float best = float.MaxValue; Vector3 bestA = Vector3.zero, bestB = Vector3.zero;
            foreach (var a in dsFixed)
                foreach (var b in dsMoving)
                {
                    float d = (a - b).sqrMagnitude;
                    if (d < best) { best = d; bestA = a; bestB = b; }
                }
            sb.Append(", \"closest_pair_dist\": ").Append(Mathf.Sqrt(best).ToString("F5", CultureInfo.InvariantCulture));
            sb.Append(", \"closest_pair_mid\": ").Append(V((bestA + bestB) * 0.5f));
            sb.Append("}");
            return sb.ToString();
        }

        List<Vector3> CollectVertsTcp(List<MeshFilter> meshes)
        {
            var list = new List<Vector3>();
            var toTcp = _tcp.worldToLocalMatrix;
            foreach (var mf in meshes)
            {
                var verts = mf.sharedMesh.vertices;
                var m = toTcp * mf.transform.localToWorldMatrix;
                foreach (var v in verts) list.Add(m.MultiplyPoint3x4(v));
            }
            return list;
        }

        static void CollectMeshes(Transform root, string namePart, List<MeshFilter> into)
        {
            foreach (var mf in root.GetComponentsInChildren<MeshFilter>(true))
                if (mf.sharedMesh != null && mf.gameObject.name.Contains(namePart))
                    into.Add(mf);
        }

        static List<Vector3> TipSubset(List<Vector3> verts, Vector3 dir, float minS)
        {
            var list = new List<Vector3>();
            foreach (var v in verts) if (Vector3.Dot(v, dir) > minS) list.Add(v);
            return list;
        }

        static List<Vector3> Downsample(List<Vector3> verts, float cell)
        {
            var seen = new Dictionary<Vector3Int, Vector3>();
            foreach (var v in verts)
            {
                var key = new Vector3Int(Mathf.FloorToInt(v.x / cell), Mathf.FloorToInt(v.y / cell), Mathf.FloorToInt(v.z / cell));
                if (!seen.ContainsKey(key)) seen[key] = v;
            }
            return new List<Vector3>(seen.Values);
        }

        static Vector3 Centroid(List<Vector3> verts)
        {
            var s = Vector3.zero;
            foreach (var v in verts) s += v;
            return verts.Count > 0 ? s / verts.Count : Vector3.zero;
        }

        static string Bbox(List<Vector3> verts)
        {
            var mn = new Vector3(float.MaxValue, float.MaxValue, float.MaxValue);
            var mx = new Vector3(float.MinValue, float.MinValue, float.MinValue);
            foreach (var v in verts) { mn = Vector3.Min(mn, v); mx = Vector3.Max(mx, v); }
            return $"{{\"min\": {V(mn)}, \"max\": {V(mx)}}}";
        }

        static string V(Vector3 v) =>
            $"[{v.x.ToString("F5", CultureInfo.InvariantCulture)}, {v.y.ToString("F5", CultureInfo.InvariantCulture)}, {v.z.ToString("F5", CultureInfo.InvariantCulture)}]";

        void TeleportAll(float pan, float lift, float elbow, float wrist, float roll, float grip)
        {
            Teleport(0, pan); Teleport(1, lift); Teleport(2, elbow);
            Teleport(3, wrist); Teleport(4, roll); Teleport(5, grip);
        }

        void Teleport(int index, float rad)
        {
            var body = _map.bodies[index];
            body.TeleportRoot(body.transform.position, body.transform.rotation);
            body.jointPosition = new ArticulationReducedSpace(rad);
            var d = body.xDrive; d.target = rad * Mathf.Rad2Deg; body.xDrive = d;
        }

        static IEnumerator Settle(int fixedSteps)
        {
            for (int i = 0; i < fixedSteps; i++) yield return new WaitForFixedUpdate();
        }

        void CaptureCloseup(float q)
        {
            if (_cam == null) return;
            var root = _arm.transform;
            var target = _tcp.position;
            var camPos = target + root.right * -0.16f + root.up * 0.10f + root.forward * -0.20f;
            _cam.transform.position = camPos;
            _cam.transform.LookAt(target);
            _cam.Render();
            var rt = RenderTexture.GetTemporary(960, 720, 24);
            var prev = _cam.targetTexture; _cam.targetTexture = rt; _cam.Render(); _cam.targetTexture = prev;
            RenderTexture.active = rt;
            var tex = new Texture2D(960, 720, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, 960, 720), 0, 0); tex.Apply();
            RenderTexture.active = null; RenderTexture.ReleaseTemporary(rt);
            var name = q < 0.1f ? "jaw_closed_q0.png" : "jaw_open_q09.png";
            File.WriteAllBytes(Path.Combine(_outDir, name), tex.EncodeToPNG());
            Destroy(tex);
        }

        // 顎の前方 50 mm 分の頂点（1 mm で間引き）を TCP 系で別ファイルへ出す。
        void DumpClouds(float q)
        {
            var gripOriginTcp = _tcp.InverseTransformPoint(_gripperLink.position);
            var dir = (-gripOriginTcp).normalized;
            var sb = new StringBuilder();
            sb.Append("{\"q\": ").Append(q.ToString("F6", CultureInfo.InvariantCulture));
            sb.Append(", \"fixed\": [");
            AppendCloud(sb, CollectVertsTcp(_fixedMeshes), dir);
            sb.Append("], \"moving\": [");
            AppendCloud(sb, CollectVertsTcp(_movingMeshes), dir);
            sb.Append("]}");
            var name = "cloud_q" + q.ToString("F3", CultureInfo.InvariantCulture).Replace("-", "m").Replace(".", "_") + ".json";
            File.WriteAllText(Path.Combine(_outDir, name), sb.ToString());
        }

        static void AppendCloud(StringBuilder sb, List<Vector3> verts, Vector3 dir)
        {
            float sMax = float.MinValue;
            foreach (var v in verts) sMax = Mathf.Max(sMax, Vector3.Dot(v, dir));
            var front = new List<Vector3>();
            foreach (var v in verts) if (Vector3.Dot(v, dir) > sMax - 0.05f) front.Add(v);
            var ds = Downsample(front, 0.001f);
            bool first = true;
            foreach (var v in ds)
            {
                if (!first) sb.Append(", ");
                sb.Append(V(v));
                first = false;
            }
        }

        void Fail(string msg)
        {
            Debug.LogError("[W3Geo] " + msg);
            if (_outDir != null)
            {
                Directory.CreateDirectory(_outDir);
                File.WriteAllText(Path.Combine(_outDir, "geo_done.txt"), "fail: " + msg);
            }
        }

        static Transform FindByName(Transform root, string name)
        {
            if (root.name == name) return root;
            foreach (Transform c in root)
            {
                var hit = FindByName(c, name);
                if (hit != null) return hit;
            }
            return null;
        }

        static void DisableRosComponents(GameObject root)
        {
            foreach (var mb in root.GetComponentsInChildren<MonoBehaviour>(true))
            {
                var n = mb.GetType().Name;
                if (n == "SO101JointStatePublisher" || n == "SO101JointCommandSubscriber"
                    || n == "SO101ProfileStatusPublisher" || n == "SO101SafetyCore")
                    mb.enabled = false;
            }
        }
    }
}
