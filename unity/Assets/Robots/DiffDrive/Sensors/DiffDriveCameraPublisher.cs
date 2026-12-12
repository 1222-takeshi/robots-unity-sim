// DiffDrive 用の Pi Camera 相当カメラ（sensor_msgs/Image + sensor_msgs/CameraInfo）。
// このコンポーネントを付けた GameObject の位置を光学中心、向きをカメラの向きとする。
// ローカル軸は LiDAR と同じ +Z 前方 / +Y 上 / -X 左。TF（base_link -> camera_frame）は
// 出さないので、robot_state_publisher など既存の経路で別途出すこと。
// 既定値は Raspberry Pi Camera Module v2 の代表値（水平視野角 62.2 度、VGA 級）に合わせる。
// 画像は同じ GameObject の Unity Camera で描き、RenderTexture 経由で読み出す。
using System;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive
{
    public class DiffDriveCameraPublisher : MonoBehaviour
    {
        [Tooltip("画像を出すトピック（sensor_msgs/Image）")]
        public string imageTopic = DiffDriveCameraMath.DefaultImageTopic;

        [Tooltip("カメラ情報を出すトピック（sensor_msgs/CameraInfo）。画像と同じ stamp で出す")]
        public string cameraInfoTopic = DiffDriveCameraMath.DefaultCameraInfoTopic;

        [Tooltip("header.frame_id。URDF 側のカメラフレーム名に合わせる")]
        public string frameId = DiffDriveCameraMath.DefaultFrameId;

        [Tooltip("画像の幅 [px]。既定は VGA 級")]
        [Min(1)]
        public int imageWidth = DiffDriveCameraMath.DefaultWidth;

        [Tooltip("画像の高さ [px]。既定は VGA 級")]
        [Min(1)]
        public int imageHeight = DiffDriveCameraMath.DefaultHeight;

        [Tooltip("水平視野角 [deg]。既定は Pi Camera v2 のデータシート値 62.2 度")]
        [Range(1.0f, 179.0f)]
        public float horizontalFovDeg = DiffDriveCameraMath.DefaultHorizontalFovDeg;

        [Tooltip("publish 周期 [Hz]")]
        [Min(0.01f)]
        public float publishRateHz = DiffDriveCameraMath.DefaultPublishRateHz;

        [Tooltip("画素ノイズの標準偏差（0～255 のスケール）。0 で無効。照明・センサーノイズの簡易再現用")]
        [Min(0)]
        public float noiseStdDev = 0.0f;

        [Tooltip("明るさゲイン。1 が等倍。照明変化の簡易再現用")]
        [Min(0)]
        public float brightnessGain = 1.0f;

        [Tooltip("ノイズの乱数シード。フレーム番号と組み合わせて使うので、同じ進み方なら同じノイズになる")]
        public int noiseSeed = 0;

        [Tooltip("ROS-TCP-Connector の publisher queue size")]
        [Min(1)]
        public int publisherQueueSize = 10;

        [Tooltip("描画に使う Unity Camera。未設定なら同じ GameObject の Camera を使う")]
        public Camera sensorCamera;

        ROSConnection m_Ros;
        RenderTexture m_RenderTexture;
        Texture2D m_ReadbackTexture;
        bool m_Started;
        int m_StepsPerPublish = 1;
        long m_Step;
        long m_FrameIndex;

        public string ResolvedImageTopic { get; private set; }
        public string ResolvedCameraInfoTopic { get; private set; }
        public long PublishedCount { get; private set; }

        /// <summary>現在の設定から CameraInfo を作る。stamp は引数の header をそのまま使う。</summary>
        public CameraInfoMsg CreateCameraInfoMessage(HeaderMsg header)
        {
            return new CameraInfoMsg
            {
                header = header,
                height = (uint)Math.Max(0, imageHeight),
                width = (uint)Math.Max(0, imageWidth),
                distortion_model = DiffDriveCameraMath.DistortionModel,
                d = DiffDriveCameraMath.BuildDistortion(),
                k = DiffDriveCameraMath.BuildCameraMatrix(imageWidth, imageHeight, horizontalFovDeg),
                r = DiffDriveCameraMath.BuildRectification(),
                p = DiffDriveCameraMath.BuildProjectionMatrix(imageWidth, imageHeight, horizontalFovDeg),
                binning_x = 0,
                binning_y = 0,
            };
        }

        void Start()
        {
            if (!DiffDriveCameraMath.IsValidConfiguration(
                    imageWidth, imageHeight, horizontalFovDeg, publishRateHz, noiseStdDev, brightnessGain))
            {
                Debug.LogError(
                    $"[DiffDrive] invalid camera configuration size={imageWidth}x{imageHeight} " +
                    $"hFovDeg={horizontalFovDeg} rateHz={publishRateHz} noise={noiseStdDev} gain={brightnessGain}; using defaults");
                imageWidth = DiffDriveCameraMath.DefaultWidth;
                imageHeight = DiffDriveCameraMath.DefaultHeight;
                horizontalFovDeg = DiffDriveCameraMath.DefaultHorizontalFovDeg;
                publishRateHz = DiffDriveCameraMath.DefaultPublishRateHz;
                noiseStdDev = 0.0f;
                brightnessGain = 1.0f;
            }

            if (sensorCamera == null)
                sensorCamera = GetComponent<Camera>();
            if (sensorCamera == null)
            {
                Debug.LogError("[DiffDrive] camera publisher needs a Unity Camera on the same GameObject");
                return;
            }

            ResolvedImageTopic = string.IsNullOrEmpty(imageTopic) ? DiffDriveCameraMath.DefaultImageTopic : imageTopic;
            ResolvedCameraInfoTopic = string.IsNullOrEmpty(cameraInfoTopic)
                ? DiffDriveCameraMath.DefaultCameraInfoTopic
                : cameraInfoTopic;

            sensorCamera.fieldOfView = DiffDriveCameraMath.VerticalFovDeg(imageWidth, imageHeight, horizontalFovDeg);
            sensorCamera.aspect = (float)imageWidth / imageHeight;
            sensorCamera.nearClipPlane = 0.05f;
            sensorCamera.farClipPlane = 30.0f;

            m_RenderTexture = new RenderTexture(imageWidth, imageHeight, 16, RenderTextureFormat.ARGB32)
            {
                name = "DiffDriveCameraRenderTexture",
                antiAliasing = 1,
            };
            sensorCamera.targetTexture = m_RenderTexture;
            m_ReadbackTexture = new Texture2D(imageWidth, imageHeight, TextureFormat.RGB24, false);

            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<ImageMsg>(ResolvedImageTopic, Mathf.Max(1, publisherQueueSize), false);
            m_Ros.RegisterPublisher<CameraInfoMsg>(ResolvedCameraInfoTopic, Mathf.Max(1, publisherQueueSize), false);
            m_StepsPerPublish = DiffDriveTimeMath.StepsPerPublish(publishRateHz, Time.fixedDeltaTime);
            m_Started = true;
            Debug.Log(
                $"[DiffDrive] publish {ResolvedImageTopic} + {ResolvedCameraInfoTopic} frame={frameId} " +
                $"size={imageWidth}x{imageHeight} hFovDeg={horizontalFovDeg:F1} " +
                $"every {m_StepsPerPublish} physics steps ({publishRateHz:F1} Hz requested)");
        }

        void FixedUpdate()
        {
            if (!m_Started)
                return;
            if (m_Step++ % m_StepsPerPublish != 0)
                return;

            PublishImage();
        }

        void PublishImage()
        {
            // publish のタイミングで描き直し、その時点の姿勢の画像を送る。
            sensorCamera.Render();

            RenderTexture previous = RenderTexture.active;
            RenderTexture.active = m_RenderTexture;
            m_ReadbackTexture.ReadPixels(new Rect(0, 0, imageWidth, imageHeight), 0, 0);
            m_ReadbackTexture.Apply();
            RenderTexture.active = previous;

            // Connector は送信スレッドで後からシリアライズするので、毎回新しい配列を作る。
            byte[] raw = m_ReadbackTexture.GetRawTextureData();
            var data = new byte[raw.Length];
            Array.Copy(raw, data, raw.Length);

            // Unity の描画結果は下端の行から並ぶ。ROS の画像は上端からなので上下を入れ替える。
            DiffDriveCameraMath.FlipRowsVertically(data, imageWidth, imageHeight, DiffDriveCameraMath.BytesPerPixel);
            DiffDriveCameraMath.ApplyPixelEffects(
                data, brightnessGain, noiseStdDev, unchecked(noiseSeed + (int)m_FrameIndex));

            var header = new HeaderMsg
            {
                stamp = DiffDriveTimeMath.CreateTimeMsg(Time.fixedTimeAsDouble),
                frame_id = frameId,
            };
            var image = new ImageMsg
            {
                header = header,
                height = (uint)imageHeight,
                width = (uint)imageWidth,
                encoding = DiffDriveCameraMath.ImageEncoding,
                is_bigendian = 0,
                step = (uint)(imageWidth * DiffDriveCameraMath.BytesPerPixel),
                data = data,
            };

            m_Ros.Publish(ResolvedImageTopic, image);
            m_Ros.Publish(ResolvedCameraInfoTopic, CreateCameraInfoMessage(header));
            PublishedCount++;
            m_FrameIndex++;
        }

        void OnDestroy()
        {
            if (sensorCamera != null && sensorCamera.targetTexture == m_RenderTexture)
                sensorCamera.targetTexture = null;
            if (m_RenderTexture != null)
            {
                m_RenderTexture.Release();
                Destroy(m_RenderTexture);
                m_RenderTexture = null;
            }
            if (m_ReadbackTexture != null)
            {
                Destroy(m_ReadbackTexture);
                m_ReadbackTexture = null;
            }
        }
    }
}
