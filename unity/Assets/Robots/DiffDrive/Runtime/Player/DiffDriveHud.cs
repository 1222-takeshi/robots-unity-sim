// DDPlayer 用の最小 HUD。開発者が DDPlayer 単体で状態を把握するためのもので、
// 接続状態（ROS-TCP / 仮想 Pico）、/clock の時刻、最新の指令、/scan の要点だけを文字で出す。
// 凝った見た目は持たない。ROSConnection 自身の HUD は使わない（ShowHud=false）。
using System.Globalization;
using System.Text;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive
{
    public sealed class DiffDriveHud : MonoBehaviour
    {
        [Tooltip("表示の更新間隔 [s]")]
        public float refreshInterval = 0.25f;

        VirtualPicoBehaviour m_Pico;
        DiffDriveVehicleAdapter m_Adapter;
        DiffDriveClockPublisher m_Clock;
        DiffDriveLidarPublisher m_Lidar;
        string m_Text = "DDPlayer";
        float m_NextRefresh;

        void Start()
        {
            m_Pico = FindObjectOfType<VirtualPicoBehaviour>();
            m_Adapter = FindObjectOfType<DiffDriveVehicleAdapter>();
            m_Clock = FindObjectOfType<DiffDriveClockPublisher>();
            m_Lidar = FindObjectOfType<DiffDriveLidarPublisher>();
        }

        void Update()
        {
            if (Time.realtimeSinceStartup < m_NextRefresh) return;
            m_NextRefresh = Time.realtimeSinceStartup + Mathf.Max(0.05f, refreshInterval);
            m_Text = BuildText();
        }

        string BuildText()
        {
            var inv = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.AppendLine("DDPlayer");

            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            sb.AppendLine(string.Format(inv, "ROS-TCP  {0}:{1}  thread:{2}  error:{3}",
                ros.RosIPAddress, ros.RosPort,
                ros.HasConnectionThread ? "on" : "off",
                ros.HasConnectionError ? "yes" : "no"));

            if (m_Pico != null)
                sb.AppendLine(string.Format(inv, "VirtualPico  :{0}  listening:{1}  client:{2}",
                    m_Pico.BoundPort,
                    m_Pico.IsRunning ? "on" : "off",
                    m_Pico.ClientConnected ? "connected" : "-"));

            if (m_Clock != null)
                sb.AppendLine(string.Format(inv, "/clock  {0:F2} s  (count {1})",
                    m_Clock.LastPublishedSeconds, m_Clock.PublishedCount));

            if (m_Adapter != null)
                sb.AppendLine(string.Format(inv, "cmd  VEL L={0} R={1}  omega L={2:F2} R={3:F2} rad/s",
                    m_Adapter.LastTargetLeft, m_Adapter.LastTargetRight,
                    m_Adapter.LastOmegaLeftRadPerSec, m_Adapter.LastOmegaRightRadPerSec));

            if (m_Lidar != null)
            {
                string nearest = float.IsInfinity(m_Lidar.LastNearestRange)
                    ? "-"
                    : m_Lidar.LastNearestRange.ToString("F2", inv) + " m";
                sb.AppendLine(string.Format(inv, "/scan  beams={0}  nearest={1}  (count {2})",
                    m_Lidar.LastBeamCount, nearest, m_Lidar.PublishedCount));
            }

            return sb.ToString();
        }

        void OnGUI()
        {
            GUI.Box(new Rect(10, 10, 470, 118), "");
            GUI.Label(new Rect(16, 14, 458, 110), m_Text);
        }
    }
}
