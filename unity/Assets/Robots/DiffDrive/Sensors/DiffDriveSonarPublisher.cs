// DiffDrive 用の超音波センサー（sensor_msgs/Range）。
// このコンポーネントを付けた GameObject の位置を計測原点、向きをセンサーの正面とする。
// ローカル軸は LiDAR と同じ +Z 前方 / +Y 上 / -X 左。TF は出さないので、
// robot_state_publisher など既存の経路で別途出すこと。
// 測距はコーン近似（DiffDriveSonarMath の複数レイ）で検出し、値の決定は
// SelectRange（中心軸の距離を基本とし、軸上に当たりが無い場合のみコーン最短）
// による。既存の LiDAR と同じ RaycastNonAlloc の使い方を土台にする。
// 1コンポーネントが1本のセンサーに対応し、前方複数本はコンポーネントを
// 複数置いて topic と frame_id を分ける。
// 既定値は HC-SR04 級モジュールの代表値（0.02～4.0 m、ビーム角 約15 度、10 Hz）。
// 送信には同梱生成クラスではなく DiffDriveRangeMsg を使う。現行 ROS 2 の Range にある
// 末尾の variance を含む定義でないと、購読側がデシリアライズできないため。
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive
{
    public class DiffDriveSonarPublisher : MonoBehaviour
    {
        const int RaycastBufferSize = 64;

        [Tooltip("出すトピック（sensor_msgs/Range）")]
        public string topic = DiffDriveSonarMath.DefaultTopic;

        [Tooltip("Range.header.frame_id。URDF 側のセンサーフレーム名に合わせる")]
        public string frameId = DiffDriveSonarMath.DefaultFrameId;

        [Tooltip("最小距離 [m]（センサーの有効範囲の下限として Range.min_range に出す）")]
        [Min(0)]
        public float rangeMin = DiffDriveSonarMath.DefaultRangeMin;

        [Tooltip("最大距離 [m]。これより遠いものは当たらなかった扱い")]
        [Min(0.01f)]
        public float rangeMax = DiffDriveSonarMath.DefaultRangeMax;

        [Tooltip("ビームの全角 [rad]。HC-SR04 級で約 0.26 rad（15 度）")]
        [Range(0.01f, 3.0f)]
        public float fieldOfViewRad = DiffDriveSonarMath.DefaultFieldOfViewRad;

        [Tooltip("コーン近似に使うレイの本数")]
        [Min(1)]
        public int rayCount = DiffDriveSonarMath.DefaultRayCount;

        [Tooltip("publish 周期 [Hz]")]
        [Min(0.01f)]
        public float publishRateHz = DiffDriveSonarMath.DefaultPublishRateHz;

        [Tooltip("測距の分散 [m^2]（Range.variance）。0 は分散不明として解釈される")]
        [Min(0)]
        public float rangeVariance = DiffDriveSonarMath.DefaultRangeVariance;

        [Tooltip("ROS-TCP-Connector の publisher queue size")]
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

        [Tooltip("Scene ビュー / Game ビューにコーンのレイを描く（確認用）")]
        public bool drawDebugRays = false;

        readonly RaycastHit[] m_Hits = new RaycastHit[RaycastBufferSize];
        ROSConnection m_Ros;
        bool m_Started;
        int m_StepsPerPublish = 1;
        long m_Step;

        public string ResolvedTopic { get; private set; }
        public long PublishedCount { get; private set; }

        /// <summary>直近の測距 [m]。当たらなければ +∞。</summary>
        public float LastRange { get; private set; } = DiffDriveSonarMath.NoReturn;

        /// <summary>測距値から Range メッセージを作る。</summary>
        public DiffDriveRangeMsg CreateRangeMessage(HeaderMsg header, float range)
        {
            return new DiffDriveRangeMsg
            {
                header = header,
                radiation_type = DiffDriveRangeMsg.ULTRASOUND,
                field_of_view = fieldOfViewRad,
                min_range = rangeMin,
                max_range = rangeMax,
                range = range,
                variance = rangeVariance,
            };
        }

        void Start()
        {
            if (!DiffDriveSonarMath.IsValidConfiguration(rangeMin, rangeMax, fieldOfViewRad, rayCount, publishRateHz, rangeVariance))
            {
                Debug.LogError(
                    $"[DiffDrive] invalid sonar configuration range=[{rangeMin}, {rangeMax}] " +
                    $"fovRad={fieldOfViewRad} rays={rayCount} rateHz={publishRateHz}; using defaults");
                rangeMin = DiffDriveSonarMath.DefaultRangeMin;
                rangeMax = DiffDriveSonarMath.DefaultRangeMax;
                fieldOfViewRad = DiffDriveSonarMath.DefaultFieldOfViewRad;
                rayCount = DiffDriveSonarMath.DefaultRayCount;
                publishRateHz = DiffDriveSonarMath.DefaultPublishRateHz;
                rangeVariance = DiffDriveSonarMath.DefaultRangeVariance;
            }

            ResolvedTopic = string.IsNullOrEmpty(topic) ? DiffDriveSonarMath.DefaultTopic : topic;
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<DiffDriveRangeMsg>(ResolvedTopic, Mathf.Max(1, publisherQueueSize), false);
            m_StepsPerPublish = DiffDriveTimeMath.StepsPerPublish(publishRateHz, Time.fixedDeltaTime);
            m_Started = true;
            Debug.Log(
                $"[DiffDrive] publish {ResolvedTopic} frame={frameId} range=[{rangeMin:F2}, {rangeMax:F2}] " +
                $"fovRad={fieldOfViewRad:F3} rays={rayCount} " +
                $"every {m_StepsPerPublish} physics steps ({publishRateHz:F1} Hz requested)");
        }

        void FixedUpdate()
        {
            if (!m_Started)
                return;
            if (m_Step++ % m_StepsPerPublish != 0)
                return;

            PublishRange();
        }

        void PublishRange()
        {
            var candidates = new float[rayCount];
            Vector3 origin = transform.position;

            for (int i = 0; i < rayCount; i++)
            {
                DiffDriveSonarMath.ConeDirection(i, rayCount, fieldOfViewRad, out float x, out float y, out float z);
                // TransformDirection ではなく回転だけを使う（親のスケールで角度を歪めない）。
                Vector3 direction = transform.rotation * new Vector3(x, y, z);
                bool hit = TryMeasure(origin, direction, out float distance);
                candidates[i] = DiffDriveSonarMath.SanitizeRange(hit, distance, rangeMax);

                if (drawDebugRays)
                {
                    float length = hit && candidates[i] < rangeMax ? candidates[i] : rangeMax;
                    Debug.DrawRay(origin, direction * length, hit ? Color.red : Color.green, 1.0f / publishRateHz);
                }
            }

            // 中心軸のレイ。測距値は軸上の距離を基本とする（SelectRange）。
            Vector3 axisDirection = transform.rotation * Vector3.forward;
            bool axisHit = TryMeasure(origin, axisDirection, out float axisDistance);
            float axisRange = DiffDriveSonarMath.SanitizeRange(axisHit, axisDistance, rangeMax);

            float range = DiffDriveSonarMath.SelectRange(
                axisRange, DiffDriveSonarMath.ReduceRange(candidates));
            LastRange = range;

            var header = new HeaderMsg
            {
                stamp = DiffDriveTimeMath.CreateTimeMsg(Time.fixedTimeAsDouble),
                frame_id = frameId,
            };
            m_Ros.Publish(ResolvedTopic, CreateRangeMessage(header, range));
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
