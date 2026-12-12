// DiffDriveCameraMath の EditMode テスト。幾何（視野角・焦点距離・CameraInfo の行列）と
// 画素処理（上下反転・明るさ・ノイズ）を確認する。
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveCameraMathTests
    {
        [Test]
        public void Defaults_MatchPiCameraV2Basis()
        {
            Assert.AreEqual("/camera/image_raw", DiffDriveCameraMath.DefaultImageTopic);
            Assert.AreEqual("/camera/camera_info", DiffDriveCameraMath.DefaultCameraInfoTopic);
            Assert.AreEqual("camera_frame", DiffDriveCameraMath.DefaultFrameId);
            Assert.AreEqual(640, DiffDriveCameraMath.DefaultWidth);
            Assert.AreEqual(480, DiffDriveCameraMath.DefaultHeight);
            Assert.AreEqual(62.2f, DiffDriveCameraMath.DefaultHorizontalFovDeg, 1e-4f);
            Assert.AreEqual("rgb8", DiffDriveCameraMath.ImageEncoding);
        }

        [Test]
        public void VerticalFov_ForVgaAnd62Deg_IsAbout48Point8()
        {
            // Pi Camera v2 のデータシート値（垂直 48.8 度）とほぼ一致すること。
            float vfov = DiffDriveCameraMath.VerticalFovDeg(640, 480, 62.2f);
            Assert.AreEqual(48.8f, vfov, 0.3f);
        }

        [Test]
        public void FocalLengths_AreNearlyEqualForSquarePixels()
        {
            DiffDriveCameraMath.FocalLengths(640, 480, 62.2f, out double fx, out double fy);
            Assert.Greater(fx, 0.0);
            Assert.AreEqual(fx, fy, 1.0);
            // 320 / tan(31.1 deg) ≒ 530.9
            Assert.AreEqual(530.9, fx, 1.5);
        }

        [Test]
        public void CameraMatrix_HasPrincipalPointAtCenter()
        {
            double[] k = DiffDriveCameraMath.BuildCameraMatrix(640, 480, 62.2f);
            Assert.AreEqual(9, k.Length);
            Assert.AreEqual(320.0, k[2], 1e-9);
            Assert.AreEqual(240.0, k[5], 1e-9);
            Assert.AreEqual(1.0, k[8], 1e-9);
            Assert.AreEqual(0.0, k[1], 1e-9);
            Assert.AreEqual(0.0, k[3], 1e-9);
        }

        [Test]
        public void ProjectionMatrix_HasZeroTranslationForMonocular()
        {
            double[] p = DiffDriveCameraMath.BuildProjectionMatrix(640, 480, 62.2f);
            Assert.AreEqual(12, p.Length);
            Assert.AreEqual(320.0, p[2], 1e-9);
            Assert.AreEqual(240.0, p[6], 1e-9);
            Assert.AreEqual(0.0, p[3], 1e-9);
            Assert.AreEqual(0.0, p[7], 1e-9);
            Assert.AreEqual(0.0, p[11], 1e-9);
            Assert.AreEqual(1.0, p[10], 1e-9);
        }

        [Test]
        public void Distortion_IsAllZero()
        {
            double[] d = DiffDriveCameraMath.BuildDistortion();
            Assert.AreEqual(5, d.Length);
            foreach (double v in d)
                Assert.AreEqual(0.0, v, 1e-12);
        }

        [Test]
        public void IsValidConfiguration_AcceptsDefaultsAndRejectsBadValues()
        {
            Assert.IsTrue(DiffDriveCameraMath.IsValidConfiguration(640, 480, 62.2f, 10.0f, 0.0f, 1.0f));
            Assert.IsFalse(DiffDriveCameraMath.IsValidConfiguration(0, 480, 62.2f, 10.0f, 0.0f, 1.0f));
            Assert.IsFalse(DiffDriveCameraMath.IsValidConfiguration(640, 480, 180.0f, 10.0f, 0.0f, 1.0f));
            Assert.IsFalse(DiffDriveCameraMath.IsValidConfiguration(640, 480, 62.2f, 0.0f, 0.0f, 1.0f));
            Assert.IsFalse(DiffDriveCameraMath.IsValidConfiguration(640, 480, 62.2f, 10.0f, -1.0f, 1.0f));
            Assert.IsFalse(DiffDriveCameraMath.IsValidConfiguration(640, 480, 62.2f, 10.0f, 0.0f, -0.5f));
            Assert.IsFalse(DiffDriveCameraMath.IsValidConfiguration(640, 480, float.NaN, 10.0f, 0.0f, 1.0f));
        }

        [Test]
        public void FlipRowsVertically_SwapsTopAndBottomRows()
        {
            // 2x2、1画素3バイト。上行 = 1、下行 = 2 で埋める。
            var data = new byte[]
            {
                1, 1, 1, 1, 1, 1,
                2, 2, 2, 2, 2, 2,
            };
            DiffDriveCameraMath.FlipRowsVertically(data, 2, 2, 3);
            for (int i = 0; i < 6; i++)
                Assert.AreEqual(2, data[i]);
            for (int i = 6; i < 12; i++)
                Assert.AreEqual(1, data[i]);
        }

        [Test]
        public void FlipRowsVertically_WithWrongLength_DoesNothing()
        {
            var data = new byte[] { 1, 2, 3 };
            DiffDriveCameraMath.FlipRowsVertically(data, 2, 2, 3);
            Assert.AreEqual(new byte[] { 1, 2, 3 }, data);
        }

        [Test]
        public void ApplyPixelEffects_IdentityLeavesDataUnchanged()
        {
            var data = new byte[] { 10, 100, 200, 255 };
            DiffDriveCameraMath.ApplyPixelEffects(data, 1.0f, 0.0f, 42);
            Assert.AreEqual(new byte[] { 10, 100, 200, 255 }, data);
        }

        [Test]
        public void ApplyPixelEffects_GainScalesAndClamps()
        {
            var data = new byte[] { 10, 100, 200 };
            DiffDriveCameraMath.ApplyPixelEffects(data, 2.0f, 0.0f, 42);
            Assert.AreEqual(new byte[] { 20, 200, 255 }, data);
        }

        [Test]
        public void ApplyPixelEffects_NoiseIsDeterministicPerSeed()
        {
            var a = new byte[256];
            var b = new byte[256];
            var c = new byte[256];
            for (int i = 0; i < a.Length; i++)
                a[i] = b[i] = c[i] = 128;

            DiffDriveCameraMath.ApplyPixelEffects(a, 1.0f, 10.0f, 7);
            DiffDriveCameraMath.ApplyPixelEffects(b, 1.0f, 10.0f, 7);
            DiffDriveCameraMath.ApplyPixelEffects(c, 1.0f, 10.0f, 8);

            Assert.AreEqual(a, b);
            Assert.AreNotEqual(a, c);
        }
    }
}
