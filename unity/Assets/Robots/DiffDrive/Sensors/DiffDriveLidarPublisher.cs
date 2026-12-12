// DiffDrive 用の /scan（sensor_msgs/LaserScan）。
// このコンポーネントを付けた GameObject の位置を計測原点、向きをセンサー平面の向きとする。
// ローカル軸は +Z 前方 / +Y 上 / -X 左。TF（base_link -> laser_frame）は出さないので、
// robot_state_publisher など既存の経路で別途出すこと。
// 既定値は diff-drive-robot の YDLIDAR X4 設定（360 度、0.12～8.0 m、5 Hz、laser_frame）に合わせる。
// 角度刻みは実機の固定値が ROS 側資料に無いため、シミュレータ側の設定として beamCount で決める。
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive
{
    public class DiffDriveLidarPublisher : MonoBehaviour
    {
        const int RaycastBufferSize = 64;

        [Tooltip("出すトピック（sensor_msgs/LaserScan）")]
        public string topic = DiffDriveLidarMath.DefaultTopic;

        [Tooltip("LaserScan.header.frame_id。URDF の laser_frame に合わせる")]
        public string frameId = DiffDriveLidarMath.DefaultFrameId;

        [Tooltip("1 スキャンのビーム数。既定 360 本 = 1 度刻み")]
        [Min(3)]
        public int beamCount = DiffDriveLidarMath.DefaultBeamCount;

        [Tooltip("最小距離 [m]")]
        [Min(0)]
        public float rangeMin = DiffDriveLidarMath.DefaultRangeMin;

        [Tooltip("最大距離 [m]。これより遠いものは当たらなかった扱い")]
        [Min(0.01f)]
        public float rangeMax = DiffDriveLidarMath.DefaultRangeMax;

        [Tooltip("publish 周期 [Hz]")]
        [Min(0.01f)]
        public float publishRateHz = DiffDriveLidarMath.DefaultPublishRateHz;

        [Tooltip("ROS-TCP-Connector の publisher queue size。Endpoint 側で公開 QoS の depth に対応付くかは実接続で確認する")]
        [Min(1)]
        public int publisherQueueSize = 10;

        [Tooltip("障害物として数えるレイヤー。自機のコライダーを含めない運用が基本")]
        public LayerMask obstacleMask = ~0;

        [Tooltip("Raycast でトリガーを障害物として数えるか")]
        public QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.Ignore;

        [Tooltip("この Transform の子孫のコライダーを無視する（自機のルートを想定。未設定なら無視しない）")]
        public Transform ignoredRoot;

        [Tooltip("個別に無視するコライダー")]
        public Collider[] ignoredColliders;

        [Tooltip("Scene ビュー / Game ビューにレイを描く（確認用）。実行中は visualizationTopic でも切り替える")]
        public bool drawDebugRays = false;

        [Tooltip("スキャン可視化を切り替えるトピック（std_msgs/Bool。true で表示、false で非表示）")]
        public string visualizationTopic = DiffDriveLidarMath.DefaultVisualizationTopic;

        readonly RaycastHit[] m_Hits = new RaycastHit[RaycastBufferSize];
        ROSConnection m_Ros;
        bool m_Started;
        int m_StepsPerPublish = 1;
        long m_Step;

        public string ResolvedTopic { get; private set; }
        public string ResolvedVisualizationTopic { get; private set; }

        /// <summary>スキャン可視化（デバッグレイ描画）が有効かどうか。/scan の送信には影響しない。</summary>
        public bool ScanVisualizationEnabled => drawDebugRays;
        public long PublishedCount { get; private set; }

        /// <summary>直近のスキャンのビーム数（未送信なら 0）。表示・確認用。</summary>
        public int LastBeamCount { get; private set; }

        /// <summary>直近のスキャンで最も近かった有効な距離 [m]。有効な返りが無ければ +∞。表示・確認用。</summary>
        public float LastNearestRange { get; private set; } = float.PositiveInfinity;
        public float ScanTime => publishRateHz > 0.0f ? 1.0f / publishRateHz : 0.0f;

        void Start()
        {
            if (!DiffDriveLidarMath.IsValidConfiguration(beamCount, rangeMin, rangeMax, publishRateHz))
            {
                Debug.LogError(
                    $"[DiffDrive] invalid LiDAR configuration beamCount={beamCount} range=[{rangeMin}, {rangeMax}] rateHz={publishRateHz}; using defaults");
                beamCount = DiffDriveLidarMath.DefaultBeamCount;
                rangeMin = DiffDriveLidarMath.DefaultRangeMin;
                rangeMax = DiffDriveLidarMath.DefaultRangeMax;
                publishRateHz = DiffDriveLidarMath.DefaultPublishRateHz;
            }

            ResolvedTopic = string.IsNullOrEmpty(topic) ? DiffDriveLidarMath.DefaultTopic : topic;
            ResolvedVisualizationTopic = string.IsNullOrEmpty(visualizationTopic)
                ? DiffDriveLidarMath.DefaultVisualizationTopic
                : visualizationTopic;
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<LaserScanMsg>(ResolvedTopic, Mathf.Max(1, publisherQueueSize), false);
            m_Ros.Subscribe<BoolMsg>(ResolvedVisualizationTopic, OnScanVisualizationMessage);
            m_StepsPerPublish = DiffDriveTimeMath.StepsPerPublish(publishRateHz, Time.fixedDeltaTime);
            m_Started = true;
            Debug.Log(
                $"[DiffDrive] publish {ResolvedTopic} frame={frameId} beams={beamCount} " +
                $"every {m_StepsPerPublish} physics steps ({publishRateHz:F1} Hz requested) " +
                $"scanViz={(drawDebugRays ? "on" : "off")} vizTopic={ResolvedVisualizationTopic}");
        }

        void FixedUpdate()
        {
            if (!m_Started)
                return;
            if (m_Step++ % m_StepsPerPublish != 0)
                return;

            PublishScan();
        }

        /// <summary>
        /// スキャン可視化の有効・無効を切り替える。描画だけを変え、/scan の測定と送信は変えない。
        /// </summary>
        public void SetScanVisualization(bool enabled)
        {
            if (drawDebugRays == enabled)
                return;
            drawDebugRays = enabled;
            Debug.Log($"[DiffDrive] scanViz={(enabled ? "on" : "off")}");
        }

        /// <summary>visualizationTopic（std_msgs/Bool）の受け手。状態の設定なので、来た値をそのまま現在の状態にする。</summary>
        public void OnScanVisualizationMessage(BoolMsg msg)
        {
            SetScanVisualization(msg.data);
        }

        void PublishScan()
        {
            var ranges = new float[beamCount];
            Vector3 origin = transform.position;

            for (int i = 0; i < beamCount; i++)
            {
                float angle = DiffDriveLidarMath.AngleAt(i, beamCount);
                DiffDriveLidarMath.UnityLocalDirection(angle, out float x, out float y, out float z);

                // TransformDirection ではなく回転だけを使う（親のスケールで角度を歪めない）。
                Vector3 direction = transform.rotation * new Vector3(x, y, z);
                bool hit = TryMeasure(origin, direction, out float distance);
                ranges[i] = DiffDriveLidarMath.SanitizeRange(hit, distance, rangeMin, rangeMax);

                if (drawDebugRays)
                {
                    float length = hit && ranges[i] > 0.0f ? ranges[i] : rangeMax;
                    Debug.DrawRay(origin, direction * length, hit ? Color.red : Color.green, ScanTime);
                }
            }

            // Connector は送信スレッドで後からシリアライズするので、毎回新しいメッセージと配列を作る。
            var msg = new LaserScanMsg
            {
                header = new HeaderMsg
                {
                    stamp = DiffDriveTimeMath.CreateTimeMsg(Time.fixedTimeAsDouble),
                    frame_id = frameId,
                },
                angle_min = DiffDriveLidarMath.AngleMin,
                angle_max = DiffDriveLidarMath.AngleMax(beamCount),
                angle_increment = DiffDriveLidarMath.AngleIncrement(beamCount),
                // Unity では全ビームを同じ物理ステップで測るため、ビーム間の時間は 0。
                time_increment = 0.0f,
                scan_time = ScanTime,
                range_min = rangeMin,
                range_max = rangeMax,
                ranges = ranges,
                intensities = new float[0],
            };

            float nearest = float.PositiveInfinity;
            for (int i = 0; i < ranges.Length; i++)
                if (ranges[i] > 0.0f && ranges[i] < nearest) nearest = ranges[i];
            LastBeamCount = ranges.Length;
            LastNearestRange = nearest;

            m_Ros.Publish(ResolvedTopic, msg);
            PublishedCount++;
        }

        bool TryMeasure(Vector3 origin, Vector3 direction, out float distance)
        {
            int count = Physics.RaycastNonAlloc(
                origin, direction, m_Hits, rangeMax, obstacleMask, queryTriggerInteraction);

            float best = float.PositiveInfinity;
            for (int i = 0; i < count; i++)
            {
                RaycastHit hit = m_Hits[i];
                if (hit.collider == null || IsIgnored(hit.collider))
                    continue;
                if (hit.distance < best)
                    best = hit.distance;
            }

            distance = best;
            return !float.IsPositiveInfinity(best);
        }

        bool IsIgnored(Collider candidate)
        {
            if (candidate == null)
                return true;

            if (ignoredRoot != null && (candidate.transform == ignoredRoot || candidate.transform.IsChildOf(ignoredRoot)))
                return true;

            if (ignoredColliders == null)
                return false;

            for (int i = 0; i < ignoredColliders.Length; i++)
                if (ignoredColliders[i] == candidate)
                    return true;

            return false;
        }
    }
}
