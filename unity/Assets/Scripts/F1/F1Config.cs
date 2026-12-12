// F1 疎通スパイク用の設定と共通処理（robots-unity-sim / docs/F1_README.md）
// - 接続先（Humble=10000 / Jazzy=10001）を決めて、ROSConnection が Start で接続する前に書き込む
// - コマンドライン引数で上書きできる（プレーヤービルドで GUI なしに試験するため。手順 2-8）
//     -rosIP 127.0.0.1  -rosPort 10001  -f1Distro jazzy  -f1QuitAfter 300  -f1EvalDir /path/to/eval/<run_id>
// - /f1/control（std_msgs/String）で "load_start" / "load_stop" / "rtt_reset" を受け取り、ほかの部品に知らせる
// - ログは "[F1] key=value ..." 形式（Editor.log / プレーヤーのログを tools/mac/*.sh が grep する）
// 使っている Connector API（v0.7.0 の ROSConnection.cs で確認）:
//   ROSConnection.GetOrCreateInstance(), RosIPAddress, RosPort, Subscribe<T>(), ROSConnection.k_Version
using System;
using System.IO;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.F1
{
    public enum F1Target { Humble = 10000, Jazzy = 10001 }

    [DefaultExecutionOrder(-1000)] // ROSConnection.Start()（ConnectOnStart）より前に接続先を書き込む
    public class F1Config : MonoBehaviour
    {
        public static F1Config Instance { get; private set; }
        public static event Action<string> ControlReceived;

        [Tooltip("接続先。Humble=10000、Jazzy=10001（docs/F1_README.md）")]
        public F1Target target = F1Target.Humble;
        public string rosIP = "127.0.0.1";
        [Tooltip("0 なら target のポートを使う")]
        public int rosPortOverride = 0;
        public string controlTopic = "/f1/control";

        public string Distro { get; private set; }
        public int Port { get; private set; }
        public string EvalDir { get; private set; } = "";
        float m_QuitAfter = 0f;

        void Awake()
        {
            Instance = this;
            Distro = target == F1Target.Jazzy ? "jazzy" : "humble";
            Port = rosPortOverride > 0 ? rosPortOverride : (int)target;

            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                switch (args[i])
                {
                    case "-rosIP": rosIP = args[i + 1]; break;
                    case "-rosPort": Port = int.Parse(args[i + 1]); break;
                    case "-f1Distro": Distro = args[i + 1]; break;
                    case "-f1QuitAfter": m_QuitAfter = float.Parse(args[i + 1], System.Globalization.CultureInfo.InvariantCulture); break;
                    case "-f1EvalDir": EvalDir = args[i + 1]; break;
                }
            }

            Application.runInBackground = true; // NFR-F1-5（エディタは Preferences の Interaction Mode も設定する）

            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.RosIPAddress = rosIP;
            ros.RosPort = Port;

#if ROS2
            const string protocol = "ROS2";
#else
            const string protocol = "ROS1";
#endif
            Log($"config distro={Distro} ip={rosIP} port={Port} unity={Application.unityVersion} " +
                $"connector={ROSConnection.k_Version} protocol_define={protocol} platform={Application.platform} " +
                $"runInBackground={Application.runInBackground}");
#if !ROS2
            Debug.LogError("[F1] Scripting Define に ROS2 がありません。Robotics > ROS Settings で Protocol を ROS2 にしてください（FR-F1-4）");
#endif
        }

        void Start()
        {
            ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>(controlTopic, msg =>
            {
                Log($"control cmd={msg.data}");
                ControlReceived?.Invoke(msg.data);
            });
        }

        void Update()
        {
            if (m_QuitAfter > 0f && Time.realtimeSinceStartup > m_QuitAfter)
            {
                Log("quit reason=f1QuitAfter");
                m_QuitAfter = 0f;
                Application.Quit();
            }
        }

        public static void Log(string body)
        {
            Debug.Log("[F1] " + body);
        }

        /// <summary>-f1EvalDir が指定されていればそこに1行追記する（CSV など）</summary>
        public void AppendEval(string fileName, string line)
        {
            if (string.IsNullOrEmpty(EvalDir)) return;
            try
            {
                Directory.CreateDirectory(EvalDir);
                File.AppendAllText(Path.Combine(EvalDir, fileName), line + "\n");
            }
            catch (Exception e)
            {
                Debug.LogWarning("[F1] eval write failed: " + e.Message);
            }
        }
    }
}
