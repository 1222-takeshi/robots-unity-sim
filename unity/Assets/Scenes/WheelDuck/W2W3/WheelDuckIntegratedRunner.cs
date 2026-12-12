using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using Robots.SO101;
using UnityEngine;

namespace WheelDuck.W2W3
{
    // ホイールダック風統合シーンの試行ランナー（W2/W3）。
    // 役割は3つ:
    //  1) B1 把持: グリッパの閉指令（drive target が閉側）で関節が落ち着き、
    //     対象物中心が TCP から 0.03 m 以内にあるときに FixedJoint で gripper_link へ接続する。
    //     開指令でグリッパが開いたら解放する。
    //  2) 記録: sim 時刻・TCP 世界位置・対象物世界位置・グリッパ状態を CSV に残す。
    //  3) 撮影: 専用カメラから一定間隔でフレームを PNG 保存する（後段で動画化）。
    // 環境変数: WD_OUT（出力先）, WD_TARGET（対象物名）, WD_CAPTURE（1 で撮影）
    public sealed class WheelDuckIntegratedRunner : MonoBehaviour
    {
        const float AttachMaxTcpDist = 0.03f;
        const float AttachGripRad = 0.12f;
        const float CloseTargetDeg = 8f;
        const float ReleaseTargetDeg = 25f;
        const float ReleaseOpenRad = 0.35f;

        string _outDir;
        string _targetName = "PickObject_Cube40";
        bool _capture;
        SO101Arm _arm;
        SO101JointMap _map;
        Transform _tcp;
        Rigidbody _objRb;
        Camera _cam;
        RenderTexture _rt;
        Texture2D _tex;
        StreamWriter _csv;
        FixedJoint _joint;
        bool _attached;
        float _lastGripPos;
        float _gripStillTime;
        float _openCmdTime = -1f;
        int _frameIdx;
        double _nextCaptureAt;
        double _startSimTime = -1;
        bool _finished;

        IEnumerator Start()
        {
            _outDir = Environment.GetEnvironmentVariable("WD_OUT");
            if (string.IsNullOrEmpty(_outDir)) _outDir = "/tmp/wheelduck-w2w3";
            var t = Environment.GetEnvironmentVariable("WD_TARGET");
            if (!string.IsNullOrEmpty(t)) _targetName = t;
            _capture = Environment.GetEnvironmentVariable("WD_CAPTURE") == "1";
            Directory.CreateDirectory(_outDir);
            Directory.CreateDirectory(Path.Combine(_outDir, "frames"));

            _arm = FindFirstObjectByType<SO101Arm>();
            if (_arm == null) { Fail("SO101Arm not found"); yield break; }
            _map = _arm.Map;
            _tcp = FindByName(_arm.transform, "gripper_frame_link");
            var objGo = GameObject.Find(_targetName);
            if (objGo != null) _objRb = objGo.GetComponent<Rigidbody>();
            if (_tcp == null || _objRb == null) { Fail($"parts missing tcp={_tcp != null} obj={_objRb != null}"); yield break; }

            var camGo = GameObject.Find("W2W3Camera");
            if (camGo != null) _cam = camGo.GetComponent<Camera>();
            if (_capture && _cam != null)
            {
                _rt = new RenderTexture(960, 720, 24);
                _tex = new Texture2D(960, 720, TextureFormat.RGB24, false);
            }

            _csv = new StreamWriter(Path.Combine(_outDir, "timeseries.csv"));
            _csv.WriteLine("sim_time,tcp_x,tcp_y,tcp_z,obj_x,obj_y,obj_z,grip_pos,grip_target_deg,attached,tcp_qx,tcp_qy,tcp_qz,tcp_qw,obj_qx,obj_qy,obj_qz,obj_qw");
            LogEvent("runner_start", "");
            StartCoroutine(FinishWatcher());
        }

        IEnumerator FinishWatcher()
        {
            var finishPath = Path.Combine(_outDir, "finish.txt");
            while (!_finished)
            {
                if (File.Exists(finishPath))
                {
                    yield return new WaitForSecondsRealtime(2f);
                    LogEvent("finish", "");
                    _csv?.Flush();
                    File.WriteAllText(Path.Combine(_outDir, "run_done.txt"), "done");
                    _finished = true;
                    yield break;
                }
                yield return new WaitForSecondsRealtime(0.5f);
            }
        }

        void FixedUpdate()
        {
            if (_arm == null || _tcp == null || _objRb == null || _finished) return;
            double simNow = Time.fixedTimeAsDouble;
            if (_startSimTime < 0) _startSimTime = simNow;
            var gripBody = _map.bodies[5];
            float gripPos = gripBody.jointPosition[0];
            float gripTargetDeg = gripBody.xDrive.target;

            // B1 の発動条件（W4 の定義）：閉じた時点で対象物中心が TCP から 0.03 m 以内。
            // 40 mm の立方体では顎は物理的に 0 まで閉じ切らない（対象物が逃げる）ため、
            // 「閉じた時点」は顎が十分に閉じた位置（0.12 rad 以下）に達した最初の時点とする。
            if (!_attached)
            {
                if (gripTargetDeg <= CloseTargetDeg && gripPos <= AttachGripRad)
                {
                    float dist = Vector3.Distance(_tcp.position, _objRb.position);
                    if (dist <= AttachMaxTcpDist) Attach(dist);
                }
                _openCmdTime = -1f;
            }
            else
            {
                if (gripTargetDeg >= ReleaseTargetDeg)
                {
                    if (_openCmdTime < 0) _openCmdTime = (float)simNow;
                    if (gripPos >= ReleaseOpenRad || simNow - _openCmdTime > 1.5) Release();
                }
            }

            var tp = _tcp.position; var op = _objRb.position;
            var tq = _tcp.rotation; var oq = _objRb.rotation;
            _csv.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "{0:F3},{1:F4},{2:F4},{3:F4},{4:F4},{5:F4},{6:F4},{7:F4},{8:F2},{9},{10:F4},{11:F4},{12:F4},{13:F4},{14:F4},{15:F4},{16:F4},{17:F4}",
                simNow, tp.x, tp.y, tp.z, op.x, op.y, op.z, gripPos, gripTargetDeg, _attached ? 1 : 0,
                tq.x, tq.y, tq.z, tq.w, oq.x, oq.y, oq.z, oq.w));
            _csv.Flush();

            if (_capture && _cam != null && simNow >= _nextCaptureAt)
            {
                _nextCaptureAt = simNow + 0.125;
                CaptureFrame($"frame_{_frameIdx:D5}.png");
                _frameIdx++;
            }
        }

        void Attach(float dist)
        {
            _joint = _objRb.gameObject.AddComponent<FixedJoint>();
            _joint.connectedArticulationBody = _map.bodies[4];
            _joint.anchor = Vector3.zero;
            _joint.connectedAnchor = _map.bodies[4].transform.InverseTransformPoint(_objRb.position);
            _joint.enableCollision = false;
            _joint.breakForce = Mathf.Infinity;
            _joint.breakTorque = Mathf.Infinity;
            _attached = true;
            var inTcp = _tcp.InverseTransformPoint(_objRb.position);
            LogEvent("attach", $"tcp_dist={dist:F4} obj_in_tcp={Fmt(inTcp)}");
            CaptureEvent("event_attach.png");
        }

        void Release()
        {
            if (_joint != null) Destroy(_joint);
            _joint = null;
            _attached = false;
            var inTcp = _tcp.InverseTransformPoint(_objRb.position);
            LogEvent("release", $"obj_in_tcp={Fmt(inTcp)} obj_world={Fmt(_objRb.position)}");
            CaptureEvent("event_release.png");
        }

        void CaptureFrame(string name)
        {
            RenderTo(_rt, _tex);
            File.WriteAllBytes(Path.Combine(_outDir, "frames", name), _tex.EncodeToPNG());
        }

        void CaptureEvent(string name)
        {
            if (_cam == null) return;
            var rt = RenderTexture.GetTemporary(1280, 960, 24);
            var tex = new Texture2D(1280, 960, TextureFormat.RGB24, false);
            RenderTo(rt, tex);
            File.WriteAllBytes(Path.Combine(_outDir, name), tex.EncodeToPNG());
            RenderTexture.ReleaseTemporary(rt);
            Destroy(tex);
        }

        void RenderTo(RenderTexture rt, Texture2D tex)
        {
            var prev = _cam.targetTexture;
            _cam.targetTexture = rt;
            _cam.Render();
            _cam.targetTexture = prev;
            RenderTexture.active = rt;
            tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
            tex.Apply();
            RenderTexture.active = null;
        }

        void LogEvent(string kind, string detail)
        {
            var line = $"{{\"t\": {Time.fixedTimeAsDouble.ToString("F3", CultureInfo.InvariantCulture)}, \"event\": \"{kind}\", \"detail\": \"{detail}\"}}";
            File.AppendAllText(Path.Combine(_outDir, "events.jsonl"), line + "\n");
            Debug.Log("[WD] " + line);
        }

        static string Fmt(Vector3 v) => string.Format(CultureInfo.InvariantCulture, "({0:F4},{1:F4},{2:F4})", v.x, v.y, v.z);

        void Fail(string msg)
        {
            Debug.LogError("[WD] " + msg);
            Directory.CreateDirectory(_outDir ?? "/tmp/wheelduck-w2w3");
            File.WriteAllText(Path.Combine(_outDir ?? "/tmp/wheelduck-w2w3", "run_done.txt"), "fail: " + msg);
            _finished = true;
        }

        void OnDestroy()
        {
            _csv?.Flush();
            _csv?.Dispose();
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
    }
}
