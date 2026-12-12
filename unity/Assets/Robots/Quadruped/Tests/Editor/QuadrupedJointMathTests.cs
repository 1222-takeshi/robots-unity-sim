// QuadrupedJointMath のテスト。期待値は URDF（quadruped_description）の関節表から手で写したもの。
// URDF の関節名・範囲を変えたら、関節表（QuadrupedJointMath）とこのテストも合わせて変える。
using System.Collections.Generic;
using NUnit.Framework;
using Robots.Quadruped;

namespace Robots.Quadruped.Tests
{
    public class QuadrupedJointMathTests
    {
        const float TolDeg = 0.01f;

        static int[] Signs(int s) { var a = new int[QuadrupedJointMath.JointCount]; for (int i = 0; i < a.Length; i++) a[i] = s; return a; }

        static void Limits(int sign, out float[] lo, out float[] hi)
        {
            lo = new float[QuadrupedJointMath.JointCount];
            hi = new float[QuadrupedJointMath.JointCount];
            for (int i = 0; i < lo.Length; i++) QuadrupedJointMath.DriveLimitsDeg(i, sign, out lo[i], out hi[i]);
        }

        [Test]
        public void JointTableMatchesUrdf()
        {
            // quadruped.urdf の並び（脚 fl/fr/rl/rr、各 hip_pitch → knee）と limit。
            string[] names = { "fl_hip_pitch", "fl_knee", "fr_hip_pitch", "fr_knee", "rl_hip_pitch", "rl_knee", "rr_hip_pitch", "rr_knee" };
            string[] links = { "fl_upper_link", "fl_lower_link", "fr_upper_link", "fr_lower_link", "rl_upper_link", "rl_lower_link", "rr_upper_link", "rr_lower_link" };
            double[] lower = { -1.5708, -3.1416, -1.5708, -3.1416, -1.5708, -3.1416, -1.5708, -3.1416 };
            double[] upper = { 1.5708, 0.0, 1.5708, 0.0, 1.5708, 0.0, 1.5708, 0.0 };
            Assert.AreEqual(names.Length, QuadrupedJointMath.JointCount);
            for (int i = 0; i < names.Length; i++)
            {
                Assert.AreEqual(names[i], QuadrupedJointMath.JointName(i), $"関節名 index {i}");
                Assert.AreEqual(links[i], QuadrupedJointMath.ChildLinks[i], $"子リンク index {i}");
                Assert.AreEqual(lower[i], QuadrupedJointMath.LowerRad[i], 1e-9, $"lower index {i}");
                Assert.AreEqual(upper[i], QuadrupedJointMath.UpperRad[i], 1e-9, $"upper index {i}");
                Assert.AreEqual(i, QuadrupedJointMath.IndexOf(names[i]));
            }
            Assert.AreEqual(-1, QuadrupedJointMath.IndexOf("no_such_joint"));
        }

        [Test]
        public void DriveLimits_SignPlusOneIsUrdfInDegrees()
        {
            QuadrupedJointMath.DriveLimitsDeg(0, 1, out float lo, out float hi);
            Assert.AreEqual(-90.0002f, lo, TolDeg);
            Assert.AreEqual(90.0002f, hi, TolDeg);
            QuadrupedJointMath.DriveLimitsDeg(1, 1, out lo, out hi);
            Assert.AreEqual(-180.0004f, lo, TolDeg);
            Assert.AreEqual(0f, hi, TolDeg);
        }

        [Test]
        public void DriveLimits_SignMinusOneFlipsRange()
        {
            QuadrupedJointMath.DriveLimitsDeg(0, -1, out float lo, out float hi);
            Assert.AreEqual(-90.0002f, lo, TolDeg); // 対称範囲なので見た目は同じ
            Assert.AreEqual(90.0002f, hi, TolDeg);
            QuadrupedJointMath.DriveLimitsDeg(1, -1, out lo, out hi);
            Assert.AreEqual(0f, lo, TolDeg);          // -upper = 0
            Assert.AreEqual(180.0004f, hi, TolDeg);   // -lower = +3.1416 rad
        }

        [Test]
        public void ToDriveTarget_ConvertsAndClamps()
        {
            QuadrupedJointMath.DriveLimitsDeg(1, 1, out float lo, out float hi);
            float deg = QuadrupedJointMath.ToDriveTargetDeg(-0.5, 1, lo, hi, out bool clamped);
            Assert.IsFalse(clamped);
            Assert.AreEqual(-28.6479f, deg, 0.001f);
            deg = QuadrupedJointMath.ToDriveTargetDeg(0.5, 1, lo, hi, out clamped); // 膝の正方向は範囲外
            Assert.IsTrue(clamped);
            Assert.AreEqual(0f, deg, TolDeg);
            deg = QuadrupedJointMath.ToDriveTargetDeg(-0.5, -1, 0f, 180.0004f, out clamped);
            Assert.IsFalse(clamped);
            Assert.AreEqual(28.6479f, deg, 0.001f);
        }

        [Test]
        public void ParseCommand_OkAndPerElementHandling()
        {
            Limits(1, out var lo, out var hi);
            var result = new List<QuadrupedJointTarget>();
            var status = QuadrupedJointMath.ParseCommand(
                new[] { "fl_hip_pitch", "fl_knee", "unknown_joint", "fr_knee" },
                new double[] { 0.25, -0.5, 0.1, double.NaN },
                Signs(1), lo, hi, result);
            Assert.AreEqual(QuadrupedCommandStatus.Ok, status);
            Assert.AreEqual(4, result.Count);
            Assert.AreEqual(QuadrupedTargetStatus.Ok, result[0].status);
            Assert.AreEqual(14.3239f, result[0].targetDeg, 0.001f);
            Assert.AreEqual(QuadrupedTargetStatus.Ok, result[1].status);
            Assert.AreEqual(QuadrupedTargetStatus.UnknownJoint, result[2].status);
            Assert.AreEqual(QuadrupedTargetStatus.NotFinite, result[3].status);
            Assert.IsTrue(QuadrupedJointMath.HasUsableTarget(result));
        }

        [Test]
        public void ParseCommand_WholeMessageRejections()
        {
            Limits(1, out var lo, out var hi);
            var result = new List<QuadrupedJointTarget>();
            Assert.AreEqual(QuadrupedCommandStatus.Empty,
                QuadrupedJointMath.ParseCommand(new string[0], new double[0], Signs(1), lo, hi, result));
            Assert.AreEqual(QuadrupedCommandStatus.LengthMismatch,
                QuadrupedJointMath.ParseCommand(new[] { "fl_knee" }, new double[0], Signs(1), lo, hi, result));
            Assert.AreEqual(QuadrupedCommandStatus.DuplicateName,
                QuadrupedJointMath.ParseCommand(new[] { "fl_knee", "fl_knee" }, new double[] { 0, 0 }, Signs(1), lo, hi, result));
        }

        [Test]
        public void TimeoutLogic()
        {
            Assert.IsFalse(QuadrupedJointMath.IsTimedOut(10f, -1f, 0.5f)); // まだ 1 通も来ていない
            Assert.IsFalse(QuadrupedJointMath.IsTimedOut(10f, 9.8f, 0.5f));
            Assert.IsTrue(QuadrupedJointMath.IsTimedOut(10f, 9.4f, 0.5f));
            Assert.IsFalse(QuadrupedJointMath.IsTimedOut(10f, 0f, 0f));    // 無効設定
            Assert.AreEqual(30f, QuadrupedJointMath.TimeoutTargetDeg(QuadrupedTimeoutBehavior.KeepLastTarget, 30f, 0.0), 0.001f);
            Assert.AreEqual(57.2958f, QuadrupedJointMath.TimeoutTargetDeg(QuadrupedTimeoutBehavior.Hold, 30f, 1.0), 0.001f);
        }

        [Test]
        public void RosTimeAndStepsAndTopic()
        {
            QuadrupedJointMath.ToRosTime(1.5, out int sec, out uint nsec);
            Assert.AreEqual(1, sec); Assert.AreEqual(500000000u, nsec);
            QuadrupedJointMath.ToRosTime(-3, out sec, out nsec);
            Assert.AreEqual(0, sec); Assert.AreEqual(0u, nsec);
            Assert.AreEqual(4, QuadrupedJointMath.StepsPerPublish(50, 0.005));
            Assert.AreEqual(1, QuadrupedJointMath.StepsPerPublish(0, 0.005));
            Assert.AreEqual("/joint_states", QuadrupedJointMath.ResolveTopic("", "/joint_states"));
            Assert.AreEqual("/quadruped/joint_states", QuadrupedJointMath.ResolveTopic("quadruped", "joint_states"));
        }
    }
}
