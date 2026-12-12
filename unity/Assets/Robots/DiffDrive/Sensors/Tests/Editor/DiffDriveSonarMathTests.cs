// DiffDriveSonarMath の EditMode テスト。コーンのレイ配置と測距の決定（軸優先の選択・最短・無効値）を確認する。
using System;
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveSonarMathTests
    {
        [Test]
        public void Defaults_MatchHcSr04ClassBasis()
        {
            Assert.AreEqual("/sonar/front", DiffDriveSonarMath.DefaultTopic);
            Assert.AreEqual("sonar_front_link", DiffDriveSonarMath.DefaultFrameId);
            Assert.AreEqual(0.02f, DiffDriveSonarMath.DefaultRangeMin, 1e-6f);
            Assert.AreEqual(4.0f, DiffDriveSonarMath.DefaultRangeMax, 1e-6f);
            // ビーム角 約15 度
            Assert.AreEqual(15.0f, DiffDriveSonarMath.DefaultFieldOfViewRad * 180.0f / (float)Math.PI, 0.1f);
            Assert.AreEqual(16, DiffDriveSonarMath.DefaultRayCount);
            Assert.AreEqual(0.0001f, DiffDriveSonarMath.DefaultRangeVariance, 1e-9f);
        }

        [Test]
        public void ConeDirection_AreNormalizedAndInsideCone()
        {
            const int rays = 16;
            float fov = DiffDriveSonarMath.DefaultFieldOfViewRad;
            double maxAngle = 0.0;
            for (int i = 0; i < rays; i++)
            {
                DiffDriveSonarMath.ConeDirection(i, rays, fov, out float x, out float y, out float z);
                double length = Math.Sqrt(x * x + y * y + z * z);
                Assert.AreEqual(1.0, length, 1e-5, $"ray {i} is not normalized");
                Assert.Greater(z, 0.0f, $"ray {i} must point forward");
                double angle = Math.Acos(z / length);
                if (angle > maxAngle) maxAngle = angle;
            }
            // 最も外側のレイでもコーンの半角以内（+計算誤差）にある。
            Assert.LessOrEqual(maxAngle, fov * 0.5 + 1e-3);
            // レイが実際にコーン内へ広がっている（全部正面ではない）。
            Assert.Greater(maxAngle, fov * 0.25);
        }

        [Test]
        public void ConeDirection_IsDeterministic()
        {
            DiffDriveSonarMath.ConeDirection(3, 16, 0.26f, out float x1, out float y1, out float z1);
            DiffDriveSonarMath.ConeDirection(3, 16, 0.26f, out float x2, out float y2, out float z2);
            Assert.AreEqual(x1, x2);
            Assert.AreEqual(y1, y2);
            Assert.AreEqual(z1, z2);
        }

        [Test]
        public void ConeDirection_WithInvalidArgs_PointsForward()
        {
            DiffDriveSonarMath.ConeDirection(0, 0, 0.26f, out float x, out float y, out float z);
            Assert.AreEqual(0.0f, x);
            Assert.AreEqual(0.0f, y);
            Assert.AreEqual(1.0f, z);
        }

        [Test]
        public void SanitizeRange_PassesValidHitAndRejectsOthers()
        {
            Assert.AreEqual(1.5f, DiffDriveSonarMath.SanitizeRange(true, 1.5f, 4.0f));
            Assert.AreEqual(float.PositiveInfinity, DiffDriveSonarMath.SanitizeRange(false, 1.5f, 4.0f));
            Assert.AreEqual(float.PositiveInfinity, DiffDriveSonarMath.SanitizeRange(true, 4.5f, 4.0f));
            Assert.AreEqual(float.PositiveInfinity, DiffDriveSonarMath.SanitizeRange(true, float.NaN, 4.0f));
        }

        [Test]
        public void ReduceRange_PicksShortestValidCandidate()
        {
            var candidates = new[]
            {
                float.PositiveInfinity, 2.0f, 0.5f, float.NaN, 3.0f,
            };
            Assert.AreEqual(0.5f, DiffDriveSonarMath.ReduceRange(candidates));
        }

        [Test]
        public void ReduceRange_WithNoValidCandidate_IsInfinity()
        {
            Assert.AreEqual(float.PositiveInfinity,
                DiffDriveSonarMath.ReduceRange(new[] { float.PositiveInfinity, float.PositiveInfinity }));
            Assert.AreEqual(float.PositiveInfinity, DiffDriveSonarMath.ReduceRange(new float[0]));
            Assert.AreEqual(float.PositiveInfinity, DiffDriveSonarMath.ReduceRange(null));
        }

        [Test]
        public void ReduceRange_KeepsHitCloserThanRangeMin()
        {
            // 接触判定（閾値 0.05 m）に使うため、range_min 未満の当たりも実測として残す。
            Assert.AreEqual(0.03f, DiffDriveSonarMath.ReduceRange(new[] { 0.03f, 1.0f }), 1e-6f);
        }

        [Test]
        public void SelectRange_PrefersAxisRange()
        {
            // 軸上の当たりがある場合は、コーン内にそれより短い当たりが
            // あっても軸上の距離を返す（後段は軸上の距離として配置する）。
            Assert.AreEqual(1.914f, DiffDriveSonarMath.SelectRange(1.914f, 1.885f), 1e-6f);
            Assert.AreEqual(0.03f, DiffDriveSonarMath.SelectRange(0.03f, 0.5f), 1e-6f);
        }

        [Test]
        public void SelectRange_FallsBackToConeWhenAxisMisses()
        {
            // 軸上に当たりが無い（軸外の障害物）場合はコーン最短で検知する。
            Assert.AreEqual(0.8f, DiffDriveSonarMath.SelectRange(float.PositiveInfinity, 0.8f), 1e-6f);
            Assert.AreEqual(0.8f, DiffDriveSonarMath.SelectRange(float.NaN, 0.8f), 1e-6f);
            Assert.AreEqual(float.PositiveInfinity,
                DiffDriveSonarMath.SelectRange(float.PositiveInfinity, float.PositiveInfinity));
        }

        [Test]
        public void MountDefaults_MatchDesignedPlacement()
        {
            // 取り付けの設計値（docs/sim-cam-sonar-mounting.md in diff-drive-robot）。
            Assert.AreEqual(0.10f, DiffDriveSonarMath.DefaultMountForwardM, 1e-6f);
            Assert.AreEqual(0.10f, DiffDriveSonarMath.DefaultMountUpM, 1e-6f);
            Assert.AreEqual(0.05f, DiffDriveSonarMath.DefaultMountSideM, 1e-6f);
            Assert.AreEqual(45.0f, DiffDriveSonarMath.DefaultMountYawDeg, 1e-6f);
            Assert.AreEqual(7.0f, DiffDriveSonarMath.DefaultMountTiltDeg, 1e-6f);
        }

        [Test]
        public void FloorReturnDistance_PreviousPlacement_ReproducesObservedFloorReturn()
        {
            // 旧配置（床面から 0.0536 m・水平）では床反射が約 0.42 m で
            // 返っていた実測（Sim Cam 計測の引き継ぎ事実）と整合すること。
            float distance = DiffDriveSonarMath.FloorReturnDistanceM(
                0.0536f, 0.0f, DiffDriveSonarMath.DefaultFieldOfViewRad);
            Assert.AreEqual(0.42, distance, 0.02);
        }

        [Test]
        public void FloorReturnDistance_DesignedPlacement_StaysBeyondRangeMax()
        {
            // 設計配置（床面から約 0.134 m・上向き 7 度）では、コーン下端が
            // 床面に当たる距離が測距上限を超え、床反射が返らないこと。
            float distance = DiffDriveSonarMath.FloorReturnDistanceM(
                0.0336f + DiffDriveSonarMath.DefaultMountUpM,
                DiffDriveSonarMath.DefaultMountTiltDeg,
                DiffDriveSonarMath.DefaultFieldOfViewRad);
            Assert.Greater(distance, DiffDriveSonarMath.DefaultRangeMax);
        }

        [Test]
        public void FloorReturnDistance_TiltBeyondHalfAngle_NeverReachesFloor()
        {
            float distance = DiffDriveSonarMath.FloorReturnDistanceM(
                0.10f, 10.0f, DiffDriveSonarMath.DefaultFieldOfViewRad);
            Assert.AreEqual(float.PositiveInfinity, distance);
            Assert.AreEqual(float.PositiveInfinity,
                DiffDriveSonarMath.FloorReturnDistanceM(0.0f, 0.0f, 0.26f));
        }

        [Test]
        public void IsValidConfiguration_AcceptsDefaultsAndRejectsBadValues()
        {
            Assert.IsTrue(DiffDriveSonarMath.IsValidConfiguration(0.02f, 4.0f, 0.26f, 16, 10.0f, 0.0001f));
            Assert.IsFalse(DiffDriveSonarMath.IsValidConfiguration(4.0f, 0.02f, 0.26f, 16, 10.0f, 0.0001f));
            Assert.IsFalse(DiffDriveSonarMath.IsValidConfiguration(0.02f, 4.0f, 0.0f, 16, 10.0f, 0.0001f));
            Assert.IsFalse(DiffDriveSonarMath.IsValidConfiguration(0.02f, 4.0f, 0.26f, 0, 10.0f, 0.0001f));
            Assert.IsFalse(DiffDriveSonarMath.IsValidConfiguration(0.02f, 4.0f, 0.26f, 16, 0.0f, 0.0001f));
            Assert.IsFalse(DiffDriveSonarMath.IsValidConfiguration(0.02f, 4.0f, 0.26f, 16, 10.0f, -0.0001f));
            Assert.IsFalse(DiffDriveSonarMath.IsValidConfiguration(0.02f, 4.0f, 0.26f, 16, 10.0f, float.NaN));
        }
    }
}
