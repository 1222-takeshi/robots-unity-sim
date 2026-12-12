// DiffDrive の Pi Camera 相当カメラの幾何と画素処理（Unity の Camera や ROS 送信に依存しない）。
// 既定値は Raspberry Pi Camera Module v2 の代表値に合わせる。
//   水平視野角 62.2 度・垂直視野角 48.8 度はデータシート値。解像度 640x480（4:3）のとき
//   水平 62.2 度から計算した垂直視野角は約 48.7 度で、データシート値とほぼ一致する。
// ROS のカメラの約束: 画像は上端の行から並び、CameraInfo はピンホールモデルで表す。
// Unity の描画結果は下端の行から並ぶので、送信前に FlipRowsVertically で上下を入れ替える。
// 歪みは再現しない（d は全て 0、distortion_model は plumb_bob）。
using System;

namespace Robots.DiffDrive
{
    public static class DiffDriveCameraMath
    {
        public const string DefaultImageTopic = "/camera/image_raw";
        public const string DefaultCameraInfoTopic = "/camera/camera_info";
        public const string DefaultFrameId = "camera_frame";
        public const int DefaultWidth = 640;
        public const int DefaultHeight = 480;
        public const float DefaultHorizontalFovDeg = 62.2f;
        public const float DefaultPublishRateHz = 10.0f;
        public const string ImageEncoding = "rgb8";
        public const int BytesPerPixel = 3;
        public const string DistortionModel = "plumb_bob";

        // 取り付け位置の暫定値（base_link 原点から、ROS 座標の前方・上方 [m]）。
        // 車体前面の上部を想定した値で、実機の取り付け位置が決まったら合わせる。
        public const float DefaultMountForwardM = 0.09f;
        public const float DefaultMountUpM = 0.08f;

        /// <summary>縦横比と水平視野角から垂直視野角 [deg] を求める。</summary>
        public static float VerticalFovDeg(int width, int height, float horizontalFovDeg)
        {
            if (width <= 0 || height <= 0 || !IsFinite(horizontalFovDeg) || horizontalFovDeg <= 0.0f || horizontalFovDeg >= 180.0f)
                return 0.0f;
            double halfH = Math.Tan(horizontalFovDeg * Math.PI / 360.0);
            double halfV = halfH * height / width;
            return (float)(2.0 * Math.Atan(halfV) * 180.0 / Math.PI);
        }

        /// <summary>ピンホールモデルの焦点距離 [px]。主点は画像中心とする。</summary>
        public static void FocalLengths(int width, int height, float horizontalFovDeg, out double fx, out double fy)
        {
            fx = 0.0;
            fy = 0.0;
            if (width <= 0 || height <= 0 || !IsFinite(horizontalFovDeg) || horizontalFovDeg <= 0.0f || horizontalFovDeg >= 180.0f)
                return;
            double halfH = Math.Tan(horizontalFovDeg * Math.PI / 360.0);
            fx = (width * 0.5) / halfH;
            fy = (height * 0.5) / (halfH * height / width);
        }

        /// <summary>CameraInfo.k（3x3、行優先）。</summary>
        public static double[] BuildCameraMatrix(int width, int height, float horizontalFovDeg)
        {
            FocalLengths(width, height, horizontalFovDeg, out double fx, out double fy);
            return new[]
            {
                fx, 0.0, width * 0.5,
                0.0, fy, height * 0.5,
                0.0, 0.0, 1.0,
            };
        }

        /// <summary>CameraInfo.p（3x4、行優先）。単眼なので平行移動成分は 0。</summary>
        public static double[] BuildProjectionMatrix(int width, int height, float horizontalFovDeg)
        {
            FocalLengths(width, height, horizontalFovDeg, out double fx, out double fy);
            return new[]
            {
                fx, 0.0, width * 0.5, 0.0,
                0.0, fy, height * 0.5, 0.0,
                0.0, 0.0, 1.0, 0.0,
            };
        }

        /// <summary>CameraInfo.d。歪みは再現しないので全て 0（plumb_bob の5係数）。</summary>
        public static double[] BuildDistortion()
        {
            return new double[5];
        }

        /// <summary>CameraInfo.r（3x3 単位行列）。</summary>
        public static double[] BuildRectification()
        {
            return new[]
            {
                1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0,
            };
        }

        public static bool IsValidConfiguration(
            int width, int height, float horizontalFovDeg, float publishRateHz,
            float noiseStdDev, float brightnessGain)
        {
            return width > 0 && height > 0
                   && IsFinite(horizontalFovDeg) && horizontalFovDeg > 0.0f && horizontalFovDeg < 180.0f
                   && IsFinite(publishRateHz) && publishRateHz > 0.0f
                   && IsFinite(noiseStdDev) && noiseStdDev >= 0.0f
                   && IsFinite(brightnessGain) && brightnessGain >= 0.0f;
        }

        /// <summary>
        /// 画素の並びを上下反転する（下端から並ぶ Unity の描画結果を、ROS の上端からの並びにする）。
        /// 長さが width * height * bytesPerPixel と一致しない場合は何もしない。
        /// </summary>
        public static void FlipRowsVertically(byte[] data, int width, int height, int bytesPerPixel)
        {
            if (data == null || width <= 0 || height <= 0 || bytesPerPixel <= 0)
                return;
            int rowBytes = width * bytesPerPixel;
            if (data.Length != rowBytes * height)
                return;

            var row = new byte[rowBytes];
            for (int y = 0; y < height / 2; y++)
            {
                int top = y * rowBytes;
                int bottom = (height - 1 - y) * rowBytes;
                Array.Copy(data, top, row, 0, rowBytes);
                Array.Copy(data, bottom, data, top, rowBytes);
                Array.Copy(row, 0, data, bottom, rowBytes);
            }
        }

        /// <summary>
        /// 明るさゲインとガウスノイズを画素へ適用する（照明変化とセンサーノイズの簡易再現）。
        /// seed が同じなら結果は同じになる。ゲイン 1・ノイズ 0 のときは何もしない。
        /// </summary>
        public static void ApplyPixelEffects(byte[] data, float brightnessGain, float noiseStdDev, int seed)
        {
            if (data == null)
                return;
            bool gainIdentity = Math.Abs(brightnessGain - 1.0f) < 1e-6f;
            if ((gainIdentity && noiseStdDev <= 0.0f) || !IsFinite(brightnessGain) || !IsFinite(noiseStdDev))
                return;

            var random = new Random(seed);
            double spare = 0.0;
            bool hasSpare = false;
            for (int i = 0; i < data.Length; i++)
            {
                double value = data[i] * brightnessGain;
                if (noiseStdDev > 0.0f)
                {
                    // Box-Muller 法で標準正規分布を1つ取る（2回に1回は前回の余りを使う）。
                    double gaussian;
                    if (hasSpare)
                    {
                        gaussian = spare;
                        hasSpare = false;
                    }
                    else
                    {
                        double u1 = 1.0 - random.NextDouble();
                        double u2 = random.NextDouble();
                        double radius = Math.Sqrt(-2.0 * Math.Log(u1));
                        gaussian = radius * Math.Cos(2.0 * Math.PI * u2);
                        spare = radius * Math.Sin(2.0 * Math.PI * u2);
                        hasSpare = true;
                    }
                    value += gaussian * noiseStdDev;
                }

                if (value < 0.0) value = 0.0;
                if (value > 255.0) value = 255.0;
                data[i] = (byte)Math.Round(value);
            }
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }
    }
}
