// DDPlayer 用の設定と起動引数の受け口（F1 の F1Config と同じ役割）。
// - ROSConnection が Start で接続する前に、接続先を書き込む
// - 仮想 Pico の待ち受けポートは、VirtualPicoBehaviour がサーバを作る前に書き込む
// - コマンドライン引数で上書きできる（プレーヤーを GUI なしで確認するため）
//     -rosIP 127.0.0.1  -rosPort 10001  -picoPort 9000  -ddQuitAfter 300  -ddEvalDir /path/to/eval/<run_id>  -profile /path/to/unit.yaml
// - ログは "[DiffDrive] key=value ..." 形式（プレーヤーのログを grep して確認する）
using System;
using System.Globalization;
using System.IO;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive
{
    [DefaultExecutionOrder(-1000)] // ROSConnection の接続開始と VirtualPicoBehaviour の Awake より前に設定を書き込む
    public sealed class DiffDrivePlayerConfig : MonoBehaviour
    {
        public static DiffDrivePlayerConfig Instance { get; private set; }

        [Tooltip("ROS-TCP-Endpoint の接続先 IP")]
        public string rosIP = "127.0.0.1";
        [Tooltip("ROS-TCP-Endpoint の接続先ポート（Jazzy は 10001）")]
        public int rosPort = 10001;
        [Tooltip("仮想 Pico の待ち受けポート")]
        public int picoPort = 9000;

        public string EvalDir { get; private set; } = "";
        /// <summary>個体プロファイルのパス（-profile）。DiffDriveProfileLoader が読む。</summary>
        public string ProfilePath { get; private set; } = "";
        float m_QuitAfter = 0f;
        bool m_QuitSent;

        void Awake()
        {
            Instance = this;

            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                switch (args[i])
                {
                    case "-rosIP": rosIP = args[i + 1]; break;
                    case "-rosPort":
                        if (int.TryParse(args[i + 1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int port))
                            rosPort = port;
                        break;
                    case "-picoPort":
                        if (int.TryParse(args[i + 1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int picoValue))
                            picoPort = picoValue;
                        break;
                    case "-ddQuitAfter":
                        if (float.TryParse(args[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out float quit))
                            m_QuitAfter = quit;
                        break;
                    case "-ddEvalDir": EvalDir = args[i + 1]; break;
                    case "-profile": ProfilePath = args[i + 1]; break;
                }
            }

            Application.runInBackground = true;

            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.RosIPAddress = rosIP;
            ros.RosPort = rosPort;

            var pico = FindObjectOfType<VirtualPicoBehaviour>();
            bool picoConfigured = pico != null && pico.ConfigurePort(picoPort);

            Debug.Log($"[DiffDrive] config ip={rosIP} port={rosPort} picoPort={picoPort} picoConfigured={picoConfigured} " +
                      $"unity={Application.unityVersion} connector={ROSConnection.k_Version}");
        }

        void Update()
        {
            if (m_QuitAfter > 0f && !m_QuitSent && Time.realtimeSinceStartup > m_QuitAfter)
            {
                m_QuitSent = true;
                Debug.Log("[DiffDrive] quit reason=ddQuitAfter");
                Application.Quit();
            }
        }

        /// <summary>-ddEvalDir が指定されていればそこに1行追記する（結合確認の結果記録用）。</summary>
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
                Debug.LogWarning("[DiffDrive] eval write failed: " + e.Message);
            }
        }
    }
}
