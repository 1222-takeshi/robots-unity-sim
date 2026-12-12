// プレイモードの駆動確認（バッチ実行用）。
// シーンを開いて機体のルートを固定し、Play に入って /joint_commands と同じ変換
// （QuadrupedJointMath + QuadrupedDriveConfig の sign）で目標を入れ、関節の読み値が
// ROS の向き・大きさに合うかを実測する。結果は <repo>/eval/quadruped_q7_drive_check.txt に残す。
// 終了コード: 0 = 一致（PASS）、2 = 符号が逆（config の sign を反転して再実行）、1 = それ以外。
// ドライブの符号はこの実測で決める。歩行の成否は判定しない（Q-7 の対象外）。
using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.Quadruped.Editor
{
    [InitializeOnLoad]
    public static class QuadrupedDriveCheck
    {
        const string StageKey = "QuadrupedDriveCheck.Stage";
        const string StartKey = "QuadrupedDriveCheck.StartRealtime";
        const string DriveStartKey = "QuadrupedDriveCheck.DriveStart";
        const string ReturnStartKey = "QuadrupedDriveCheck.ReturnStart";
        const string HipReadKey = "QuadrupedDriveCheck.HipRead";
        const string KneeReadKey = "QuadrupedDriveCheck.KneeRead";
        const string CodeKey = "QuadrupedDriveCheck.ExitCode";
        const float TolRad = 0.08f;
        const double HipTarget = 0.30;
        const double KneeTarget = -0.30;

        static QuadrupedDriveCheck()
        {
            EditorApplication.update += Update;
            EditorApplication.playModeStateChanged += OnPlayModeChanged;
        }

        public static void RunBatch()
        {
            try
            {
                var scene = EditorSceneManager.OpenScene(QuadrupedModelBuilder.ScenePath);
                var robot = UnityEngine.Object.FindFirstObjectByType<QuadrupedRobot>();
                if (robot == null) { Fail("シーンに QuadrupedRobot がありません", 1); return; }
                foreach (var ab in robot.GetComponentsInChildren<ArticulationBody>())
                    if (ab.isRoot) ab.immovable = true; // 機体を固定して関節の追従だけを見る（シーンは保存しない）
                SessionState.SetString(StageKey, "waitenter");
                SessionState.SetFloat(StartKey, (float)EditorApplication.timeSinceStartup);
                EditorApplication.EnterPlaymode();
            }
            catch (Exception e) { Fail($"開始に失敗: {e.Message}", 1); }
        }

        static void Update()
        {
            string stage = SessionState.GetString(StageKey, "");
            if (stage == "") return;
            if (EditorApplication.timeSinceStartup - SessionState.GetFloat(StartKey, 0f) > 180)
            { Fail("タイムアウト（180 秒）", 1); return; }
            if (!EditorApplication.isPlaying) return;
            var robot = UnityEngine.Object.FindFirstObjectByType<QuadrupedRobot>();
            if (robot == null || robot.Map == null || !robot.Map.Complete) return;
            float now = Time.fixedTime;
            switch (stage)
            {
                case "waitenter":
                    if (now > 0.3f)
                    {
                        SetTarget(robot, QuadrupedJointMath.IndexOf("fl_hip_pitch"), HipTarget);
                        SetTarget(robot, QuadrupedJointMath.IndexOf("fl_knee"), KneeTarget);
                        SessionState.SetFloat(DriveStartKey, now);
                        SessionState.SetString(StageKey, "drive");
                    }
                    break;
                case "drive":
                    if (now - SessionState.GetFloat(DriveStartKey, 0f) > 2.5f)
                    {
                        SessionState.SetFloat(HipReadKey, (float)robot.PositionRad(QuadrupedJointMath.IndexOf("fl_hip_pitch")));
                        SessionState.SetFloat(KneeReadKey, (float)robot.PositionRad(QuadrupedJointMath.IndexOf("fl_knee")));
                        SetTarget(robot, QuadrupedJointMath.IndexOf("fl_hip_pitch"), 0.0);
                        SetTarget(robot, QuadrupedJointMath.IndexOf("fl_knee"), 0.0);
                        SessionState.SetFloat(ReturnStartKey, now);
                        SessionState.SetString(StageKey, "return");
                    }
                    break;
                case "return":
                    if (now - SessionState.GetFloat(ReturnStartKey, 0f) > 2.5f)
                    {
                        double hip = SessionState.GetFloat(HipReadKey, 0f);
                        double knee = SessionState.GetFloat(KneeReadKey, 0f);
                        double hipBack = robot.PositionRad(QuadrupedJointMath.IndexOf("fl_hip_pitch"));
                        double kneeBack = robot.PositionRad(QuadrupedJointMath.IndexOf("fl_knee"));
                        double maxOther = 0;
                        for (int i = 0; i < QuadrupedJointMath.JointCount; i++)
                        {
                            if (i == QuadrupedJointMath.IndexOf("fl_hip_pitch") || i == QuadrupedJointMath.IndexOf("fl_knee")) continue;
                            maxOther = Math.Max(maxOther, Math.Abs(robot.PositionRad(i)));
                        }
                        bool consistent = Math.Abs(hip - HipTarget) <= TolRad && Math.Abs(knee - KneeTarget) <= TolRad;
                        bool inverted = Math.Abs(hip + HipTarget) <= TolRad && Math.Abs(knee + KneeTarget) <= TolRad;
                        bool returned = Math.Abs(hipBack) <= TolRad && Math.Abs(kneeBack) <= TolRad;
                        int sign = robot.Map.Sign(0, robot.Config);
                        string verdict = consistent ? "CONSISTENT" : inverted ? "INVERTED" : "MISMATCH";
                        int code = consistent && returned && maxOther <= TolRad ? 0 : inverted ? 2 : 1;
                        string text =
                            $"quadruped Q-7 drive check\n" +
                            $"date: {DateTime.Now:yyyy-MM-dd HH:mm:ss}\n" +
                            $"unity: {Application.unityVersion}\n" +
                            $"config sign: {sign}\n" +
                            $"targets [rad]: fl_hip_pitch {HipTarget:F2}, fl_knee {KneeTarget:F2}\n" +
                            $"readings after 2.5 s [rad]: fl_hip_pitch {hip:F4}, fl_knee {knee:F4}\n" +
                            $"readings after return to 0 [rad]: fl_hip_pitch {hipBack:F4}, fl_knee {kneeBack:F4}\n" +
                            $"max |position| of untouched joints [rad]: {maxOther:F4}\n" +
                            $"tolerance [rad]: {TolRad}\n" +
                            $"verdict: {verdict}\n" +
                            $"result: {(code == 0 ? "PASS" : code == 2 ? "SIGN INVERTED (flip QuadrupedDriveConfig sign and rerun)" : "FAIL")}\n";
                        WriteResult(text);
                        SessionState.SetInt(CodeKey, code);
                        SessionState.SetString(StageKey, "done");
                        EditorApplication.ExitPlaymode();
                    }
                    break;
            }
        }

        static void OnPlayModeChanged(PlayModeStateChange change)
        {
            if (change != PlayModeStateChange.EnteredEditMode) return;
            if (SessionState.GetString(StageKey, "") != "done") return;
            int code = SessionState.GetInt(CodeKey, 1);
            SessionState.SetString(StageKey, "");
            Debug.Log($"[Quadruped] 駆動確認が終わりました（終了コード {code}）");
            if (Application.isBatchMode) EditorApplication.Exit(code);
        }

        static void SetTarget(QuadrupedRobot robot, int index, double rosRad)
        {
            int sign = robot.Map.Sign(index, robot.Config);
            QuadrupedJointMath.DriveLimitsDeg(index, sign, out float lo, out float hi);
            float deg = QuadrupedJointMath.ToDriveTargetDeg(rosRad, sign, lo, hi, out _);
            var ab = robot.Map.bodies[index];
            var d = ab.xDrive;
            d.target = deg;
            ab.xDrive = d;
        }

        static void Fail(string reason, int code)
        {
            WriteResult($"quadruped Q-7 drive check\nresult: FAIL\nreason: {reason}\n");
            SessionState.SetString(StageKey, "");
            Debug.LogError($"[Quadruped] 駆動確認に失敗しました: {reason}");
            if (Application.isBatchMode) EditorApplication.Exit(code);
        }

        static void WriteResult(string text)
        {
            string dir = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..", "eval"));
            Directory.CreateDirectory(dir);
            File.WriteAllText(Path.Combine(dir, "quadruped_q7_drive_check.txt"), text);
            Debug.Log($"[Quadruped] 駆動確認の結果を書きました: eval/quadruped_q7_drive_check.txt\n{text}");
        }
    }
}
