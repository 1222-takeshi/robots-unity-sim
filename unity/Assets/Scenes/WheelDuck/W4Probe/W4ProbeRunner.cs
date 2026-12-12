// W4 プローブの実行体（Play 中に動く MonoBehaviour）。
// 目的: Unity 物理で SO-101 の掴みがどの方式で成立するかを切り分ける（合否テストではない）。
// 方式:
//   A_friction              : 物理摩擦のみ（既定の物理マテリアルのまま閉じて持ち上げる）
//   A2_friction_jawpads     : 顎コライダに高摩擦マテリアルを付けた物理摩擦
//   B1_attach_fixedjoint    : 閉じた後に FixedJoint で対象物を gripper_link へ拘束（模倣学習環境の attach 相当）
//   B2_attach_kinematic     : 閉じた後に手先追従（オフセット保持）で拘束（pickplace.py の attach の実装そのもの）
//   C_hybrid                : 物理摩擦で始め、滑りを検出したら B2 の追従拘束で補助する
// 掴み成立の読みは模倣学習側の既存定義（手先＝gripper_frame_link と対象物中心が 0.03 m 以内）を流用する。
// アームの駆動は Unity 側で直接 xDrive.target を与える（ROS は使わない。指令サブスクライバ等はシーン側で無効化済み）。
// 姿勢は実測ベースの解析 IK（パン→平面2リンク＋手首）で解く。較正（関節ごとの符号・ゲイン）は開始時に実測する。
using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using Robots.SO101;
using UnityEngine;

namespace WheelDuck.W4Probe
{
    /// <summary>B2/C 用の手先追従拘束。掴んだ瞬間のオフセットと相対回転を保持して対象物を手先へ付いてこさせる。</summary>
    public sealed class KinematicFollower : MonoBehaviour
    {
        public Transform Frame;
        public Rigidbody Body;
        bool _active;
        Vector3 _off0;
        Quaternion _invQ0;
        Quaternion _objQ0;

        public bool Active => _active;

        public void Begin(Transform frame, Rigidbody body)
        {
            Frame = frame;
            Body = body;
            _off0 = body.position - frame.position;
            _invQ0 = Quaternion.Inverse(frame.rotation);
            _objQ0 = body.rotation;
            _active = true;
        }

        public void End() { _active = false; }

        void FixedUpdate()
        {
            if (!_active || Frame == null || Body == null) return;
            Quaternion dq = Frame.rotation * _invQ0;
            Body.MovePosition(Frame.position + dq * _off0);
            Body.MoveRotation(dq * _objQ0);
        }
    }

    public sealed class W4ProbeRunner : MonoBehaviour
    {
        // ---- 定数（既存の物差し・既存の約束事の流用） ----
        const float GraspTolM = 0.03f;        // pickplace.py の GRASP_TOL_M
        // 第1ラウンドの実測で判明: Unity モデルでは gripper q=+1.0（pickplace.py の GRIPPER_CLOSED_Q）で
        // 顎が大きく開き、q≈0 が閉じた状態（URDF の顎形状とも一致）。第2ラウンドは Unity 側の実際の
        // 開閉方向に合わせて、開=0.9 rad / 閉=-0.17 rad（URDF 下限）で駆動する。
        const float GripperClosedRad = -0.17f;
        const float GripperOpenRad = 0.9f;
        const float GraspHeightOffsetM = 0.01f; // 掴み時に TCP を対象物中心より少し上に置く（顎先の床干渉を避ける。通常の読み 0.03 m の内側）
        const float LiftHeightM = 0.06f;
        const float HoldSeconds = 2.0f;
        static readonly string OutRoot = System.Environment.GetEnvironmentVariable("S2R_OUT_DIR") ?? Path.Combine(Path.GetTempPath(), "s2r");
        static readonly string MediaDir = Path.Combine(OutRoot, "media");
        static readonly string ResultsPath = Path.Combine(OutRoot, "wheelduck-w4-probe-results.json");
        static readonly string DonePath = Path.Combine(OutRoot, "wheelduck-w4-probe.done");

        // ビルダーから渡される参照
        public Transform armRoot;
        public Material[] objectMaterials; // ObjDef の並びと同じ順

        // ---- 状態 ----
        SO101Arm _arm;
        ArticulationBody[] _bodies;
        Transform _tcp;          // gripper_frame_link
        Transform _gripperLink;  // gripper_link
        Vector3 _rootPos0;
        Quaternion _rootRot0;
        Camera _cam;
        KinematicFollower _follower;
        readonly float[] _targetRad = new float[SO101JointMath.JointCount];
        readonly List<ObjDef> _objects = new List<ObjDef>();
        readonly List<string> _cycleJson = new List<string>();
        string _calibrationJson = "{}";

        // 較正値
        float _az0, _gainPan = 1f, _gainLift = 1f, _gainElbow = 1f, _gainWrist = 1f;
        float _thUpper0, _thFore0, _thGrip0, _phiElbow0, _phiWrist0;
        float _lenL1, _lenL2, _lenGripIn;
        bool _calibrated;

        sealed class ObjDef
        {
            public string Name;
            public PrimitiveType Kind;
            public Vector3 Scale;
            public Vector3 Home;
            public float RestY;
            public GameObject Go;
            public Rigidbody Rb;
        }

        sealed class CycleResult
        {
            public string probe, config, obj;
            public float placementDist, shiftApproach, gripperQ, shiftClose, distAfterClose;
            public bool attachEngaged;
            public float attachSnap = -1f;
            public bool assistTriggered;
            public float assistAtDist = -1f;
            public float maxDistHold, endDist, liftGain;
            public bool dropped;
            public float ikErrApproach, ikErrGrasp, ikErrLift;
            public float rootDrift;
            public bool heldByCriterion;
            public string note = "";
        }

        void Start()
        {
            StartCoroutine(RunAll());
        }

        // ================= メイン =================

        IEnumerator RunAll()
        {
            Log("run start");
            Time.timeScale = 1.5f;
            _cam = Camera.main;
            _follower = gameObject.AddComponent<KinematicFollower>();

            _arm = armRoot.GetComponentInChildren<SO101Arm>(true);
            if (_arm == null) { Log("ERROR: SO101Arm not found"); WriteDone(); yield break; }
            // SO101Arm.Start がドライブ目標を現在位置へ合わせるのを待つ
            yield return WaitSim(0.6f);
            if (!_arm.Ready) { Log("ERROR: arm map not ready: " + string.Join(",", _arm.Map.missing)); WriteDone(); yield break; }
            _bodies = _arm.Map.bodies;
            _tcp = FindDeep(armRoot, "gripper_frame_link");
            _gripperLink = _bodies[4].transform;
            _rootPos0 = armRoot.transform.position;
            _rootRot0 = armRoot.transform.rotation;
            _rootPos0 = armRoot.transform.position;
            _rootRot0 = armRoot.transform.rotation;
            if (_tcp == null) { Log("ERROR: gripper_frame_link not found"); WriteDone(); yield break; }

            BuildObjects();
            yield return Calibrate();

            // 空掴み（顎の開閉の確認と撮影）
            yield return EmptyCloseCheck();

            string[] configs = { "A_friction", "A2_friction_jawpads", "B1_attach_fixedjoint", "B2_attach_kinematic", "C_hybrid" };
            var graspSpot = new Vector3(-0.17f, 0f, -0.16f);
            foreach (var cfg in configs)
            {
                foreach (var obj in _objects)
                {
                    string shot = null;
                    if (cfg == "A_friction" && obj.Name == "PickObject_Cube40") shot = "wheelduck_w4_r2_a_cube40_hold_2026-12-04.png";
                    else if (cfg == "A_friction" && obj.Name == "PickObject_SphereD40") shot = "wheelduck_w4_r2_a_sphere_hold_2026-12-04.png";
                    else if (cfg == "B1_attach_fixedjoint" && obj.Name == "PickObject_Cube40") shot = "wheelduck_w4_r2_b1_cube40_hold_2026-12-04.png";
                    else if (cfg == "C_hybrid" && obj.Name == "PickObject_Cube50") shot = "wheelduck_w4_r2_c_cube50_hold_2026-12-04.png";
                    yield return RunCycle("probe1_spot", cfg, obj, graspSpot, shot);
                }
            }
            // probe2: 実際のホーム位置（床置き）でのピック。摩擦と、attach の代表として B2。
            string[] configs2 = { "A_friction", "B2_attach_kinematic" };
            string[] objs2 = { "PickObject_Cube30", "PickObject_Cube40", "PickObject_SphereD40" };
            foreach (var cfg in configs2)
            {
                foreach (var name in objs2)
                {
                    var obj = _objects.Find(o => o.Name == name);
                    string shot = cfg == "A_friction" && name == "PickObject_Cube40" ? "wheelduck_w4_r2_probe2_a_cube40_2026-12-04.png" : null;
                    yield return RunCycle("probe2_home", cfg, obj, null, shot);
                }
            }

            WriteResults();
            WriteDone();
            Log("run complete");
        }

        // ================= ベンチ構築 =================

        void BuildObjects()
        {
            var root = new GameObject("PickObjects");
            AddObj(root.transform, "PickObject_Cube30", PrimitiveType.Cube, Vector3.one * 0.030f, new Vector3(-0.25f, 0.015f, -0.10f), 0);
            AddObj(root.transform, "PickObject_Cube40", PrimitiveType.Cube, Vector3.one * 0.040f, new Vector3(-0.28f, 0.020f, 0.03f), 1);
            AddObj(root.transform, "PickObject_Cube50", PrimitiveType.Cube, Vector3.one * 0.050f, new Vector3(-0.22f, 0.025f, 0.11f), 2);
            AddObj(root.transform, "PickObject_CylinderD32H64", PrimitiveType.Cylinder, new Vector3(0.032f, 0.032f, 0.032f), new Vector3(-0.31f, 0.032f, -0.03f), 3);
            AddObj(root.transform, "PickObject_SphereD40", PrimitiveType.Sphere, Vector3.one * 0.040f, new Vector3(-0.19f, 0.020f, 0.05f), 4);
            foreach (var o in _objects) o.Go.SetActive(false);
        }

        void AddObj(Transform parent, string name, PrimitiveType kind, Vector3 scale, Vector3 home, int matIndex)
        {
            var go = GameObject.CreatePrimitive(kind);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.position = home;
            go.transform.localScale = scale;
            var rb = go.AddComponent<Rigidbody>();
            rb.mass = 0.05f;
            if (objectMaterials != null && matIndex < objectMaterials.Length && objectMaterials[matIndex] != null)
            {
                var rend = go.GetComponent<Renderer>();
                if (rend != null) rend.sharedMaterial = objectMaterials[matIndex];
            }
            _objects.Add(new ObjDef { Name = name, Kind = kind, Scale = scale, Home = home, RestY = home.y, Go = go, Rb = rb });
        }

        // ================= 較正 =================

        IEnumerator Calibrate()
        {
            // ゼロ姿勢の記録
            yield return WaitSim(0.3f);
            RecordZero();
            float[] gains = new float[4];
            for (int j = 0; j < 4; j++)
            {
                var before = SnapshotAngles();
                TeleportJoint(j, 0.05f);
                yield return FixedSteps(3);
                var after = SnapshotAngles();
                if (j == 0)
                {
                    float dAz = WrapAngle(after.az - before.az);
                    gains[0] = dAz / 0.05f;
                }
                else
                {
                    float dUpper = after.thUpper - before.thUpper;
                    float dFore = after.thFore - before.thFore;
                    float dGrip = after.thGrip - before.thGrip;
                    if (j == 1) gains[1] = dUpper / 0.05f;
                    if (j == 2) gains[2] = (dFore - dUpper) / 0.05f;
                    if (j == 3) gains[3] = (dGrip - dFore) / 0.05f;
                }
                TeleportJoint(j, 0f);
                yield return FixedSteps(3);
            }
            _gainPan = gains[0]; _gainLift = gains[1]; _gainElbow = gains[2]; _gainWrist = gains[3];
            RecordZero();
            _calibrated = true;
            _calibrationJson = string.Format(CultureInfo.InvariantCulture,
                "{{\"gainPan\":{0:F3},\"gainLift\":{1:F3},\"gainElbow\":{2:F3},\"gainWrist\":{3:F3},\"lenL1\":{4:F4},\"lenL2\":{5:F4},\"lenGripInPlane\":{6:F4},\"thUpper0Deg\":{7:F2},\"thFore0Deg\":{8:F2},\"thGrip0Deg\":{9:F2},\"phiElbow0Deg\":{10:F2},\"phiWrist0Deg\":{11:F2}}}",
                _gainPan, _gainLift, _gainElbow, _gainWrist, _lenL1, _lenL2, _lenGripIn,
                _thUpper0 * Mathf.Rad2Deg, _thFore0 * Mathf.Rad2Deg, _thGrip0 * Mathf.Rad2Deg,
                _phiElbow0 * Mathf.Rad2Deg, _phiWrist0 * Mathf.Rad2Deg);
            Log("calibration: " + _calibrationJson);
        }

        struct AngleSnapshot { public float az, thUpper, thFore, thGrip; }

        AngleSnapshot SnapshotAngles()
        {
            var panP = _bodies[0].transform.position;
            var liftP = _bodies[1].transform.position;
            var elbowP = _bodies[2].transform.position;
            var wristP = _bodies[3].transform.position;
            var tcp = _tcp.position;
            Vector3 f = tcp - panP; f.y = 0f;
            if (f.sqrMagnitude < 1e-8f) f = Vector3.forward; else f.Normalize();
            return new AngleSnapshot
            {
                az = Mathf.Atan2(tcp.z - panP.z, tcp.x - panP.x),
                thUpper = PlaneAngle(elbowP - liftP, f),
                thFore = PlaneAngle(wristP - elbowP, f),
                thGrip = PlaneAngle(tcp - wristP, f),
            };
        }

        void RecordZero()
        {
            var s = SnapshotAngles();
            _az0 = s.az; _thUpper0 = s.thUpper; _thFore0 = s.thFore; _thGrip0 = s.thGrip;
            _phiElbow0 = s.thFore - s.thUpper;
            _phiWrist0 = s.thGrip - s.thFore;
            var liftP = _bodies[1].transform.position;
            var elbowP = _bodies[2].transform.position;
            var wristP = _bodies[3].transform.position;
            var tcp = _tcp.position;
            _lenL1 = Vector3.Distance(liftP, elbowP);
            _lenL2 = Vector3.Distance(elbowP, wristP);
            Vector3 grip = tcp - wristP;
            Vector3 f = tcp - _bodies[0].transform.position; f.y = 0f; f.Normalize();
            Vector3 n = new Vector3(-f.z, 0f, f.x);
            float outOfPlane = Vector3.Dot(grip, n);
            _lenGripIn = Mathf.Sqrt(Mathf.Max(0f, grip.sqrMagnitude - outOfPlane * outOfPlane));
        }

        static float PlaneAngle(Vector3 v, Vector3 fwd)
        {
            return Mathf.Atan2(v.y, v.x * fwd.x + v.z * fwd.z);
        }

        static float WrapAngle(float a)
        {
            while (a > Mathf.PI) a -= 2f * Mathf.PI;
            while (a < -Mathf.PI) a += 2f * Mathf.PI;
            return a;
        }

        // ================= IK =================

        float SolvePan(Vector3 target)
        {
            var panP = _bodies[0].transform.position;
            float azT = Mathf.Atan2(target.z - panP.z, target.x - panP.x);
            float pan = WrapAngle(azT - _az0) / _gainPan;
            return ClampJoint(0, pan);
        }

        // パンを合わせた後の現在の実測ピボットで平面 IK を解く。戻り値は (lift, elbow, wrist) [rad]。
        Vector3 SolvePitch(Vector3 target)
        {
            var liftP = _bodies[1].transform.position;
            var panP = _bodies[0].transform.position;
            Vector3 f = _tcp.position - panP; f.y = 0f; f.Normalize();
            float rT = Vector3.Dot(target - liftP, f);
            float hT = (target - liftP).y;
            float maxD = 0.98f * (_lenL1 + _lenL2);
            // グリッパを真下から外側へ倒す角 beta を、届く最小値で決める
            float beta = 0f;
            if (WristDist(rT, hT, 0f) > maxD)
            {
                float lo = 0f, hi = 1.2f;
                for (int i = 0; i < 24; i++)
                {
                    float mid = 0.5f * (lo + hi);
                    if (WristDist(rT, hT, mid) > maxD) lo = mid; else hi = mid;
                }
                beta = hi;
            }
            float wR = rT - _lenGripIn * Mathf.Sin(beta);
            float wH = hT + _lenGripIn * Mathf.Cos(beta);
            float d = Mathf.Sqrt(wR * wR + wH * wH);
            float dClamped = Mathf.Clamp(d, 0.05f, _lenL1 + _lenL2 - 0.0001f);
            float cosE = Mathf.Clamp((dClamped * dClamped - _lenL1 * _lenL1 - _lenL2 * _lenL2) / (2f * _lenL1 * _lenL2), -1f, 1f);
            float phiMag = Mathf.Acos(cosE);
            // ホーム姿勢の肘の向きと連続な側を選ぶ
            float bestPhi = 0f, bestUpper = 0f; bool first = true;
            foreach (float sgn in new[] { 1f, -1f })
            {
                float phi = sgn * phiMag;
                float thU = Mathf.Atan2(wH, wR) - Mathf.Atan2(_lenL2 * Mathf.Sin(phi), _lenL1 + _lenL2 * Mathf.Cos(phi));
                bool signMatch = Mathf.Abs(_phiElbow0) < 0.05f || Mathf.Sign(phi) == Mathf.Sign(_phiElbow0) || Mathf.Abs(phi) < 1e-4f;
                if (first || (signMatch && Mathf.Sign(phi) == Mathf.Sign(_phiElbow0)))
                {
                    if (first || signMatch) { bestPhi = phi; bestUpper = thU; first = false; }
                }
            }
            float thFore = bestUpper + bestPhi;
            float thGripT = -Mathf.PI / 2f + beta;
            float lift = (bestUpper - _thUpper0) / _gainLift;
            float elbow = (bestPhi - _phiElbow0) / _gainElbow;
            float wrist = ((thGripT - thFore) - _phiWrist0) / _gainWrist;
            return new Vector3(ClampJoint(1, lift), ClampJoint(2, elbow), ClampJoint(3, wrist));
        }

        float WristDist(float rT, float hT, float beta)
        {
            float wR = rT - _lenGripIn * Mathf.Sin(beta);
            float wH = hT + _lenGripIn * Mathf.Cos(beta);
            return Mathf.Sqrt(wR * wR + wH * wH);
        }

        float ClampJoint(int idx, float rad)
        {
            float lo = (float)SO101JointMath.LowerRad[idx];
            float hi = (float)SO101JointMath.UpperRad[idx];
            return Mathf.Clamp(rad, lo, hi);
        }

        // ================= 駆動 =================

        void SetJointTarget(int idx, float rad)
        {
            _targetRad[idx] = rad;
            var body = _bodies[idx];
            var d = body.xDrive;
            d.target = rad * Mathf.Rad2Deg; // ドライブ設定の sign は全関節 +1（Config アセットで確認済み）
            body.xDrive = d;
        }

        void TeleportJoint(int idx, float rad)
        {
            var body = _bodies[idx];
            body.jointPosition = new ArticulationReducedSpace(rad);
            SetJointTarget(idx, rad);
        }

        float JointPos(int idx)
        {
            var jp = _bodies[idx].jointPosition;
            return jp.dofCount > 0 ? jp[0] : 0f;
        }

        IEnumerator WaitJointSettled(int[] indices, float tolRad, float timeoutSec, Action onStep)
        {
            double end = Time.fixedTimeAsDouble + timeoutSec;
            while (Time.fixedTimeAsDouble < end)
            {
                yield return new WaitForFixedUpdate();
                onStep?.Invoke();
                bool ok = true;
                foreach (int i in indices)
                {
                    if (Mathf.Abs(JointPos(i) - _targetRad[i]) > tolRad) { ok = false; break; }
                }
                if (ok) yield break;
            }
        }

        IEnumerator MovePose(Vector3 tcpTarget, Action onStep, Action<float> onDone)
        {
            SetJointTarget(0, SolvePan(tcpTarget));
            yield return WaitJointSettled(new[] { 0 }, 0.02f, 1.5f, onStep);
            var p = SolvePitch(tcpTarget);
            SetJointTarget(1, p.x); SetJointTarget(2, p.y); SetJointTarget(3, p.z);
            yield return WaitJointSettled(new[] { 1, 2, 3 }, 0.025f, 2.5f, onStep);
            onDone?.Invoke(Vector3.Distance(_tcp.position, tcpTarget));
        }

        IEnumerator WaitSim(float seconds)
        {
            double end = Time.fixedTimeAsDouble + seconds;
            while (Time.fixedTimeAsDouble < end) yield return new WaitForFixedUpdate();
        }

        IEnumerator FixedSteps(int n)
        {
            for (int i = 0; i < n; i++) yield return new WaitForFixedUpdate();
        }

        // ================= 空掴み確認 =================

        IEnumerator EmptyCloseCheck()
        {
            // グリッパが見える位置へカメラを寄せ、開→閉を撮影する
            SetJointTarget(5, GripperOpenRad);
            yield return MovePose(new Vector3(-0.20f, 0.10f, -0.10f), null, null);
            yield return WaitSim(0.5f);
            AimCameraAt(_tcp.position, 0.22f);
            CapturePng(Path.Combine(MediaDir, "wheelduck_w4_r2_gripper_open_2026-12-04.png"));
            SetJointTarget(5, GripperClosedRad);
            yield return WaitSim(1.0f);
            float q = JointPos(5);
            CapturePng(Path.Combine(MediaDir, "wheelduck_w4_r2_gripper_closed_2026-12-04.png"));
            Log(string.Format(CultureInfo.InvariantCulture, "empty close: gripper q achieved = {0:F3} rad (target {1:F3})", q, GripperClosedRad));
            SetJointTarget(5, GripperOpenRad);
            yield return WaitSim(0.5f);
            ResetCamera();
        }

        // ================= サイクル =================

        IEnumerator RunCycle(string probe, string config, ObjDef obj, Vector3? spot, string shotName)
        {
            var res = new CycleResult { probe = probe, config = config, obj = obj.Name };
            res.rootDrift = Vector3.Distance(armRoot.transform.position, _rootPos0);
            Log($"cycle start: {probe} {config} {obj.Name}");

            // 対象物だけを有効化して配置する
            foreach (var o in _objects) o.Go.SetActive(o == obj);
            Vector3 place = spot.HasValue ? new Vector3(spot.Value.x, obj.RestY, spot.Value.z) : obj.Home;
            obj.Go.transform.position = place;
            obj.Go.transform.rotation = Quaternion.identity;
            obj.Rb.position = place;
            obj.Rb.rotation = Quaternion.identity;
            obj.Rb.linearVelocity = Vector3.zero;
            obj.Rb.angularVelocity = Vector3.zero;
            obj.Rb.isKinematic = false;

            SetJawPads(config == "A2_friction_jawpads");
            SetJointTarget(5, GripperOpenRad);
            yield return WaitSim(0.4f);
            Vector3 restCenter = obj.Rb.position;

            Vector3 graspTcp = restCenter + new Vector3(0f, GraspHeightOffsetM, 0f);
            Vector3 approachTcp = graspTcp + new Vector3(0f, 0.08f, 0f);

            float err = 0f;
            yield return MovePose(approachTcp, null, e => err = e);
            res.ikErrApproach = err;
            Vector3 objBeforeDescend = obj.Rb.position;
            yield return MovePose(graspTcp, null, e => err = e);
            res.ikErrGrasp = err;
            res.shiftApproach = Vector3.Distance(obj.Rb.position, objBeforeDescend);
            res.placementDist = Vector3.Distance(_tcp.position, obj.Rb.position);

            // 閉じる
            Vector3 objBeforeClose = obj.Rb.position;
            SetJointTarget(5, GripperClosedRad);
            yield return WaitSim(1.0f);
            res.gripperQ = JointPos(5);
            res.shiftClose = Vector3.Distance(obj.Rb.position, objBeforeClose);
            res.distAfterClose = Vector3.Distance(_tcp.position, obj.Rb.position);
            float objYAfterClose = obj.Rb.position.y;

            // attach 系
            FixedJoint fixedJoint = null;
            if (config == "B1_attach_fixedjoint" && res.distAfterClose <= GraspTolM)
            {
                Vector3 atPos = obj.Rb.position;
                fixedJoint = obj.Go.AddComponent<FixedJoint>();
                fixedJoint.connectedArticulationBody = _bodies[4];
                fixedJoint.connectedAnchor = _bodies[4].transform.InverseTransformPoint(atPos);
                fixedJoint.breakForce = Mathf.Infinity;
                fixedJoint.breakTorque = Mathf.Infinity;
                res.attachEngaged = true;
                yield return WaitSim(0.25f);
                res.attachSnap = Vector3.Distance(obj.Rb.position, atPos);
            }
            else if (config == "B2_attach_kinematic" && res.distAfterClose <= GraspTolM)
            {
                obj.Rb.isKinematic = true;
                _follower.Begin(_tcp, obj.Rb);
                res.attachEngaged = true;
            }

            // 持ち上げ＋保持（サンプリングと C の補助判定）
            float maxDist = res.distAfterClose;
            bool assist = false;
            float assistDist = -1f;
            Action sample = () =>
            {
                float d = Vector3.Distance(_tcp.position, obj.Rb.position);
                if (d > maxDist) maxDist = d;
                if (config == "C_hybrid" && !assist)
                {
                    if (d > GraspTolM || obj.Rb.position.y < objYAfterClose - 0.01f)
                    {
                        assist = true;
                        assistDist = d;
                        obj.Rb.isKinematic = true;
                        _follower.Begin(_tcp, obj.Rb);
                    }
                }
            };
            Vector3 liftTcp = graspTcp + new Vector3(0f, LiftHeightM, 0f);
            yield return MovePose(liftTcp, sample, e => err = e);
            res.ikErrLift = err;
            double holdEnd = Time.fixedTimeAsDouble + HoldSeconds;
            bool shotTaken = shotName == null;
            while (Time.fixedTimeAsDouble < holdEnd)
            {
                yield return new WaitForFixedUpdate();
                sample();
                if (!shotTaken && Time.fixedTimeAsDouble > holdEnd - 1.2)
                {
                    ResetCamera();
                    CapturePng(Path.Combine(MediaDir, shotName));
                    shotTaken = true;
                }
            }
            res.maxDistHold = maxDist;
            res.assistTriggered = assist;
            res.assistAtDist = assistDist;
            res.endDist = Vector3.Distance(_tcp.position, obj.Rb.position);
            res.liftGain = obj.Rb.position.y - restCenter.y;
            Vector3 horiz = obj.Rb.position - place; horiz.y = 0f;
            res.dropped = obj.Rb.position.y < restCenter.y + 0.01f || horiz.magnitude > 0.05f;
            res.heldByCriterion = res.endDist <= GraspTolM && res.liftGain >= 0.04f && !res.dropped;

            // 定番の撮影（probe1 の代表サイクル）
            if (probe == "probe1_spot" && shotName == null)
            {
                string auto = null;
                if (config == "A_friction" && obj.Name == "PickObject_Cube40") auto = "wheelduck_w4_a_cube40_hold_2026-12-04.png";
                if (config == "B2_attach_kinematic" && obj.Name == "PickObject_Cube40") auto = "wheelduck_w4_b2_cube40_hold_2026-12-04.png";
                if (config == "A_friction" && obj.Name == "PickObject_SphereD40") auto = "wheelduck_w4_a_sphere_hold_2026-12-04.png";
                if (config == "C_hybrid" && obj.Name == "PickObject_Cube50") auto = "wheelduck_w4_c_cube50_hold_2026-12-04.png";
                if (auto != null) { ResetCamera(); CapturePng(Path.Combine(MediaDir, auto)); }
            }

            // 解放して退避
            if (fixedJoint != null) Destroy(fixedJoint);
            if (_follower.Active) { _follower.End(); obj.Rb.isKinematic = false; }
            SetJointTarget(5, GripperOpenRad);
            yield return WaitSim(0.5f);
            yield return MovePose(approachTcp + new Vector3(0f, 0.04f, 0f), null, null);
            obj.Go.SetActive(false);

            _cycleJson.Add(CycleToJson(res));
            WriteResults();
            Log($"cycle done: {config} {obj.Name} placement={res.placementDist:F3} q={res.gripperQ:F2} maxDist={res.maxDistHold:F3} endDist={res.endDist:F3} lift={res.liftGain:F3} dropped={res.dropped} held={res.heldByCriterion} attach={res.attachEngaged} snap={res.attachSnap:F3} assist={res.assistTriggered}");
        }

        void SetJawPads(bool on)
        {
            PhysicsMaterial mat = null;
            if (on)
            {
                mat = new PhysicsMaterial("W4JawPad");
                mat.dynamicFriction = 1.2f;
                mat.staticFriction = 1.2f;
                mat.frictionCombine = PhysicsMaterialCombine.Maximum;
            }
            foreach (var bodyIdx in new[] { 4, 5 })
            {
                foreach (var col in _bodies[bodyIdx].transform.GetComponentsInChildren<Collider>(true))
                    col.material = mat;
            }
        }

        // ================= 撮影 =================

        void ResetCamera()
        {
            if (_cam == null) return;
            _cam.transform.position = new Vector3(-0.55f, 0.32f, -0.55f);
            _cam.transform.LookAt(new Vector3(-0.14f, 0.02f, -0.06f));
        }

        void AimCameraAt(Vector3 target, float dist)
        {
            if (_cam == null) return;
            _cam.transform.position = target + new Vector3(-dist * 0.8f, dist * 0.45f, -dist * 0.8f);
            _cam.transform.LookAt(target);
        }

        void CapturePng(string path)
        {
            if (_cam == null) return;
            var rt = new RenderTexture(1280, 720, 24);
            _cam.targetTexture = rt;
            _cam.Render();
            RenderTexture.active = rt;
            var tex = new Texture2D(1280, 720, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, 1280, 720), 0, 0);
            tex.Apply();
            _cam.targetTexture = null;
            RenderTexture.active = null;
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            File.WriteAllBytes(path, tex.EncodeToPNG());
            Destroy(rt);
            Destroy(tex);
        }

        // ================= 出力 =================

        string CycleToJson(CycleResult r)
        {
            var ci = CultureInfo.InvariantCulture;
            string F(float v) => v.ToString("F4", ci);
            return "{" +
                $"\"probe\":\"{r.probe}\",\"config\":\"{r.config}\",\"object\":\"{r.obj}\"," +
                $"\"placementDist\":{F(r.placementDist)},\"shiftApproach\":{F(r.shiftApproach)},\"gripperQ\":{F(r.gripperQ)}," +
                $"\"shiftClose\":{F(r.shiftClose)},\"distAfterClose\":{F(r.distAfterClose)}," +
                $"\"attachEngaged\":{(r.attachEngaged ? "true" : "false")},\"attachSnap\":{F(r.attachSnap)}," +
                $"\"assistTriggered\":{(r.assistTriggered ? "true" : "false")},\"assistAtDist\":{F(r.assistAtDist)}," +
                $"\"maxDistLiftHold\":{F(r.maxDistHold)},\"endDist\":{F(r.endDist)},\"liftGain\":{F(r.liftGain)}," +
                $"\"dropped\":{(r.dropped ? "true" : "false")},\"heldByCriterion\":{(r.heldByCriterion ? "true" : "false")}," +
                $"\"ikErrApproach\":{F(r.ikErrApproach)},\"ikErrGrasp\":{F(r.ikErrGrasp)},\"ikErrLift\":{F(r.ikErrLift)},\"rootDrift\":{F(r.rootDrift)}," +
                $"\"note\":\"{r.note}\"" +
                "}";
        }

        void WriteResults()
        {
            var sb = new StringBuilder();
            sb.Append("{\n\"probe\":\"W4 grasp method probe\",\"date\":\"2026-12-04\",\"graspTolM\":0.03,\"gripperClosedRad\":1.0,\n");
            sb.Append("\"calibration\":").Append(_calibrationJson).Append(",\n\"cycles\":[\n");
            sb.Append(string.Join(",\n", _cycleJson));
            sb.Append("\n]}\n");
            Directory.CreateDirectory(Path.GetDirectoryName(ResultsPath));
            File.WriteAllText(ResultsPath, sb.ToString());
        }

        void WriteDone()
        {
            File.WriteAllText(DonePath, "done\n");
        }

        static Transform FindDeep(Transform root, string name)
        {
            if (root.name == name) return root;
            foreach (Transform c in root)
            {
                var r = FindDeep(c, name);
                if (r != null) return r;
            }
            return null;
        }

        static void Log(string msg)
        {
            Debug.Log("[W4Probe] " + msg);
        }
    }
}
