// 実機の ROS-TCP-Endpoint につないで /sim/reset を受ける E2E 試験の Unity 側（相手は ros2_ws/src/sim_common_bringup/test/e2e_driver.py）。
// 環境変数: SIMRESET_E2E=1 で有効（無ければ Ignore）、SIMRESET_ROS_IP / SIMRESET_ROS_PORT、
//   SIMRESET_DELAYS=リセットの実行 n 回目にかける秒数のコンマ区切り（例 "0,2.5,0"）、
//   SIMRESET_DONE_FILE=このファイルができたら終了、SIMRESET_MAX_SECONDS=待つ上限（壁時計）
// ROS に出すものはなく、結果は "[SimResetE2E] ..." のログと SIMRESET_SUMMARY（JSON）に書く。判定は driver 側。
using System;
using System.Collections;
using System.Globalization;
using System.IO;
using NUnit.Framework;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.TestTools;

namespace Robots.SimCommon.Tests
{
    public class DelayedTarget : SimResetTarget
    {
        public float[] delays = { 0f };
        public int Count { get; private set; }
        public Vector3 Home;

        public override IEnumerator OnReset()
        {
            float d = Count < delays.Length ? delays[Count] : 0f;
            Count++;
            Debug.Log($"[SimResetE2E] target reset #{Count} delay={d:F2}s");
            transform.position = Home;
            if (d > 0f) yield return new WaitForSecondsRealtime(d);
            yield return new WaitForFixedUpdate();
        }
    }

    public class SimResetE2ETests
    {
        [UnityTest]
        public IEnumerator ServesResetRequests()
        {
            if (Environment.GetEnvironmentVariable("SIMRESET_E2E") != "1") Assert.Ignore("SIMRESET_E2E!=1");
            string ip = Environment.GetEnvironmentVariable("SIMRESET_ROS_IP") ?? "127.0.0.1";
            int port = int.Parse(Environment.GetEnvironmentVariable("SIMRESET_ROS_PORT") ?? "10000");
            string doneFile = Environment.GetEnvironmentVariable("SIMRESET_DONE_FILE");
            string summary = Environment.GetEnvironmentVariable("SIMRESET_SUMMARY");
            float maxSeconds = float.Parse(Environment.GetEnvironmentVariable("SIMRESET_MAX_SECONDS") ?? "120", CultureInfo.InvariantCulture);
            string[] ds = (Environment.GetEnvironmentVariable("SIMRESET_DELAYS") ?? "0").Split(',');
            var delays = new float[ds.Length];
            for (int i = 0; i < ds.Length; i++) delays[i] = float.Parse(ds[i], CultureInfo.InvariantCulture);
            Assert.IsNotNull(doneFile, "SIMRESET_DONE_FILE is required");

            Application.runInBackground = true;
            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.RosIPAddress = ip;
            ros.RosPort = port;

            var go = new GameObject("SimResetE2E");
            go.SetActive(false);
            var target = go.AddComponent<DelayedTarget>();
            target.delays = delays;
            target.Home = new Vector3(1, 2, 3);
            var service = go.AddComponent<SimResetService>();
            go.SetActive(true);
            Debug.Log($"[SimResetE2E] start ip={ip} port={port} delays={string.Join(",", ds)}");

            float t0 = Time.realtimeSinceStartup;
            while (!File.Exists(doneFile) && Time.realtimeSinceStartup - t0 < maxSeconds) yield return null;
            bool finished = File.Exists(doneFile);

            string json = "{\"finished\":" + (finished ? "true" : "false") +
                          ",\"executed\":" + service.ExecutedCount +
                          ",\"targetCount\":" + target.Count +
                          ",\"doneSent\":" + service.DoneSentCount +
                          ",\"replay\":" + service.ReplayCount +
                          ",\"ignored\":" + service.IgnoredCount +
                          ",\"rejected\":" + service.RejectedCount + "}";
            Debug.Log("[SimResetE2E] summary " + json);
            if (!string.IsNullOrEmpty(summary)) File.WriteAllText(summary, json);
            Assert.IsTrue(finished, "driver did not finish within " + maxSeconds + "s");
            UnityEngine.Object.Destroy(go);
        }
    }
}
