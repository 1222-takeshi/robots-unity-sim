// SO101JointMath の EditMode テスト（Window > General > Test Runner、または -runTests -testPlatform EditMode）。
using System.Collections.Generic;
using NUnit.Framework;

namespace Robots.SO101.Tests
{
    public class SO101JointMathTests
    {
        static readonly int[] Signs = { 1, 1, 1, 1, 1, 1 };
        static float[] Lower() { var a = new float[6]; for (int i = 0; i < 6; i++) a[i] = SO101JointMath.RadToDeg(SO101JointMath.LowerRad[i]); return a; }
        static float[] Upper() { var a = new float[6]; for (int i = 0; i < 6; i++) a[i] = SO101JointMath.RadToDeg(SO101JointMath.UpperRad[i]); return a; }

        [Test] public void RadToDeg_HalfPi() { Assert.AreEqual(90f, SO101JointMath.RadToDeg(System.Math.PI / 2), 1e-4f); }

        [Test] public void LimitsMatchJointTable()
        {
            // so101_joints.csv の lower_deg/upper_deg（0.1° 以内）
            float[] lo = { -110f, -100f, -96.83f, -95f, -157.21f, -10f };
            float[] hi = { 110f, 100f, 96.83f, 95f, 162.79f, 100f };
            for (int i = 0; i < 6; i++)
            {
                Assert.AreEqual(lo[i], Lower()[i], 0.1f, SO101JointMath.JointName(i));
                Assert.AreEqual(hi[i], Upper()[i], 0.1f, SO101JointMath.JointName(i));
            }
        }

        [Test] public void Clamp_AboveUpper()
        {
            float d = SO101JointMath.ToDriveTargetDeg(2.0, 1, -110f, 110f, out bool clamped);
            Assert.IsTrue(clamped); Assert.AreEqual(110f, d, 1e-5f);
        }

        [Test] public void Clamp_InsideNotClamped()
        {
            float d = SO101JointMath.ToDriveTargetDeg(0.5, 1, -110f, 110f, out bool clamped);
            Assert.IsFalse(clamped); Assert.AreEqual(28.6479f, d, 1e-3f);
        }

        [Test] public void Sign_Negative()
        {
            float d = SO101JointMath.ToDriveTargetDeg(0.5, -1, -110f, 110f, out _);
            Assert.AreEqual(-28.6479f, d, 1e-3f);
            Assert.AreEqual(-0.25, SO101JointMath.FromDriveRad(0.25, -1), 1e-12);
        }

        [Test] public void Parse_ReorderedAndPartial()
        {
            var r = new List<SO101JointTarget>();
            var st = SO101JointMath.ParseCommand(new[] { "gripper", "shoulder_pan" }, new[] { 0.3, -0.2 }, Signs, Lower(), Upper(), r);
            Assert.AreEqual(SO101CommandStatus.Ok, st);
            Assert.AreEqual(2, r.Count);
            Assert.AreEqual(5, r[0].index); Assert.AreEqual(0, r[1].index);
            Assert.AreEqual(SO101TargetStatus.Ok, r[0].status);
        }

        [Test] public void Parse_UnknownAndNaN()
        {
            var r = new List<SO101JointTarget>();
            SO101JointMath.ParseCommand(new[] { "elbow_flex", "foo", "wrist_roll" }, new[] { 0.1, 1.0, double.NaN }, Signs, Lower(), Upper(), r);
            Assert.AreEqual(SO101TargetStatus.Ok, r[0].status);
            Assert.AreEqual(SO101TargetStatus.UnknownJoint, r[1].status);
            Assert.AreEqual(SO101TargetStatus.NotFinite, r[2].status);
        }

        [Test] public void Parse_LengthMismatchDropsMessage()
        {
            var r = new List<SO101JointTarget>();
            var st = SO101JointMath.ParseCommand(new[] { "elbow_flex", "gripper" }, new[] { 0.1 }, Signs, Lower(), Upper(), r);
            Assert.AreEqual(SO101CommandStatus.LengthMismatch, st);
            Assert.AreEqual(0, r.Count);
        }

        [Test] public void Parse_AsymmetricWristRoll()
        {
            var r = new List<SO101JointTarget>();
            SO101JointMath.ParseCommand(new[] { "wrist_roll" }, new[] { -3.0 }, Signs, Lower(), Upper(), r);
            Assert.AreEqual(SO101TargetStatus.Clamped, r[0].status);
            Assert.AreEqual(-157.21f, r[0].targetDeg, 0.01f);
        }

        [Test] public void RosTime_Split()
        {
            SO101JointMath.ToRosTime(12.345, out int s, out uint ns);
            Assert.AreEqual(12, s); Assert.AreEqual(345000000u, ns);
            SO101JointMath.ToRosTime(0.9999999999, out s, out ns);
            Assert.AreEqual(1, s); Assert.AreEqual(0u, ns);
        }

        [Test] public void StepsPerPublish_50HzAt5ms() { Assert.AreEqual(4, SO101JointMath.StepsPerPublish(50, 0.005)); }

        [Test] public void TimeoutBehavior_EnumNames()
        {
            CollectionAssert.AreEqual(new[] { "Hold", "KeepLastTarget" }, System.Enum.GetNames(typeof(SO101TimeoutBehavior)));
        }

        [Test] public void TimeoutBehavior_DefaultsAndSetupValue()
        {
            Assert.AreEqual(SO101TimeoutBehavior.Hold, SO101TimeoutPolicy.ComponentDefault);
            Assert.AreEqual(SO101TimeoutBehavior.KeepLastTarget, SO101TimeoutPolicy.ArmSetupValue);
            // コンポーネントの欄の初期値が ComponentDefault であること
            var go = new UnityEngine.GameObject("t");
            try
            {
                var sub = go.AddComponent<SO101JointCommandSubscriber>();
                Assert.AreEqual(SO101TimeoutPolicy.ComponentDefault, sub.timeoutBehavior);
            }
            finally { UnityEngine.Object.DestroyImmediate(go); }
        }

        [Test] public void SetupPolicy_Decisions()
        {
            Assert.AreEqual(SO101SetupAction.Overwrite, SO101TimeoutPolicy.Decide(SO101TimeoutBehavior.Hold, false, false));
            Assert.AreEqual(SO101SetupAction.KeepExplicit, SO101TimeoutPolicy.Decide(SO101TimeoutBehavior.Hold, true, false));
            Assert.AreEqual(SO101SetupAction.Overwrite, SO101TimeoutPolicy.Decide(SO101TimeoutBehavior.Hold, true, true));
            Assert.AreEqual(SO101SetupAction.AlreadySet, SO101TimeoutPolicy.Decide(SO101TimeoutBehavior.KeepLastTarget, false, false));
            Assert.AreEqual(SO101SetupAction.AlreadySet, SO101TimeoutPolicy.Decide(SO101TimeoutBehavior.KeepLastTarget, true, true));
        }

        [Test] public void SetupPolicy_IntentionalHoldIsDistinguishedFromDefaultHold()
        {
            // 同じ Hold でも、印（timeoutBehaviorExplicit）があれば Setup を何度実行しても書き換えない
            Assert.IsFalse(SO101TimeoutPolicy.IsExplicit(false, false));
            Assert.IsTrue(SO101TimeoutPolicy.IsExplicit(true, false));
            Assert.IsTrue(SO101TimeoutPolicy.IsExplicit(false, true));
            Assert.IsTrue(SO101TimeoutPolicy.IsExplicit(true, true));
            var hold = SO101TimeoutBehavior.Hold;
            Assert.AreEqual(SO101SetupAction.Overwrite, SO101TimeoutPolicy.Decide(hold, SO101TimeoutPolicy.IsExplicit(false, false), false));
            Assert.AreEqual(SO101SetupAction.KeepExplicit, SO101TimeoutPolicy.Decide(hold, SO101TimeoutPolicy.IsExplicit(true, false), false));
            Assert.AreEqual(SO101SetupAction.KeepExplicit, SO101TimeoutPolicy.Decide(hold, SO101TimeoutPolicy.IsExplicit(false, true), false));
            // 印がある Hold は、Setup を 2 回続けても Hold のまま（1 回目の結果を 2 回目の入力にする）
            var v = hold;
            for (int i = 0; i < 2; i++)
                if (SO101TimeoutPolicy.Decide(v, SO101TimeoutPolicy.IsExplicit(true, false), false) == SO101SetupAction.Overwrite) v = SO101TimeoutPolicy.ArmSetupValue;
            Assert.AreEqual(SO101TimeoutBehavior.Hold, v);
            // 印がない既定値の Hold は 1 回で KeepLastTarget になり、2 回目は何もしない
            v = hold;
            var first = SO101TimeoutPolicy.Decide(v, false, false);
            if (first == SO101SetupAction.Overwrite) v = SO101TimeoutPolicy.ArmSetupValue;
            Assert.AreEqual(SO101SetupAction.Overwrite, first);
            Assert.AreEqual(SO101SetupAction.AlreadySet, SO101TimeoutPolicy.Decide(v, false, false));
        }

        [Test] public void TimeoutBehaviorExplicit_DefaultsToFalse()
        {
            var go = new UnityEngine.GameObject("t");
            try { Assert.IsFalse(go.AddComponent<SO101JointCommandSubscriber>().timeoutBehaviorExplicit); }
            finally { UnityEngine.Object.DestroyImmediate(go); }
        }

        [Test] public void HasUsableTarget_OnlyForOkOrClamped()
        {
            var r = new List<SO101JointTarget>();
            SO101JointMath.ParseCommand(new[] { "foo" }, new[] { 0.1 }, Signs, Lower(), Upper(), r);
            Assert.IsFalse(SO101JointMath.HasUsableTarget(r));
            SO101JointMath.ParseCommand(new[] { "foo", "gripper" }, new[] { 0.1, double.NaN }, Signs, Lower(), Upper(), r);
            Assert.IsFalse(SO101JointMath.HasUsableTarget(r));
            SO101JointMath.ParseCommand(new[] { "foo", "gripper" }, new[] { 0.1, 5.0 }, Signs, Lower(), Upper(), r);
            Assert.IsTrue(SO101JointMath.HasUsableTarget(r));   // Clamped
        }

        [Test] public void Parse_InfIsIgnored()
        {
            var r = new List<SO101JointTarget>();
            SO101JointMath.ParseCommand(new[] { "gripper", "elbow_flex" }, new[] { double.PositiveInfinity, double.NegativeInfinity }, Signs, Lower(), Upper(), r);
            Assert.AreEqual(SO101TargetStatus.NotFinite, r[0].status);
            Assert.AreEqual(SO101TargetStatus.NotFinite, r[1].status);
        }

        [Test] public void Parse_EmptyAndNullDropMessage()
        {
            var r = new List<SO101JointTarget>();
            Assert.AreEqual(SO101CommandStatus.Empty, SO101JointMath.ParseCommand(new string[0], new double[0], Signs, Lower(), Upper(), r));
            Assert.AreEqual(SO101CommandStatus.Empty, SO101JointMath.ParseCommand(null, null, Signs, Lower(), Upper(), r));
        }

        [Test] public void Parse_MorePositionsThanNamesDropsMessage()
        {
            var r = new List<SO101JointTarget>();
            Assert.AreEqual(SO101CommandStatus.LengthMismatch, SO101JointMath.ParseCommand(new[] { "gripper" }, new[] { 0.1, 0.2 }, Signs, Lower(), Upper(), r));
            Assert.AreEqual(SO101CommandStatus.LengthMismatch, SO101JointMath.ParseCommand(new[] { "gripper" }, null, Signs, Lower(), Upper(), r));
        }

        [Test] public void Parse_DuplicateNameDropsMessage()
        {
            var r = new List<SO101JointTarget>();
            Assert.AreEqual(SO101CommandStatus.DuplicateName, SO101JointMath.ParseCommand(new[] { "gripper", "gripper" }, new[] { 0.1, 0.2 }, Signs, Lower(), Upper(), r));
            Assert.AreEqual(0, r.Count);
        }

        [TestCase(4)] // wrist_roll（左右非対称）
        [TestCase(5)] // gripper（左右非対称）
        public void NegativeSign_UsesMirroredRosLimits(int index)
        {
            var signs = new[] { 1, 1, 1, 1, 1, 1 }; signs[index] = -1;
            var lo = Lower(); var hi = Upper();
            SO101JointMath.DriveLimitsDeg(index, -1, out lo[index], out hi[index]);
            string name = SO101JointMath.JointName(index);
            double up = SO101JointMath.UpperRad[index], low = SO101JointMath.LowerRad[index];
            var r = new List<SO101JointTarget>();
            // 範囲内（上限の少し内側、下限の少し内側）は丸めない
            SO101JointMath.ParseCommand(new[] { name }, new[] { up - 0.05 }, signs, lo, hi, r);
            Assert.AreEqual(SO101TargetStatus.Ok, r[0].status);
            SO101JointMath.ParseCommand(new[] { name }, new[] { low + 0.05 }, signs, lo, hi, r);
            Assert.AreEqual(SO101TargetStatus.Ok, r[0].status);
            // 範囲外（上限・下限の少し外側）は丸める。丸めた結果をドライブから戻すと URDF の限界になる
            SO101JointMath.ParseCommand(new[] { name }, new[] { up + 0.05 }, signs, lo, hi, r);
            Assert.AreEqual(SO101TargetStatus.Clamped, r[0].status);
            Assert.AreEqual(up, SO101JointMath.FromDriveRad(SO101JointMath.DegToRad(r[0].targetDeg), -1), 1e-4);
            SO101JointMath.ParseCommand(new[] { name }, new[] { low - 0.05 }, signs, lo, hi, r);
            Assert.AreEqual(SO101TargetStatus.Clamped, r[0].status);
            Assert.AreEqual(low, SO101JointMath.FromDriveRad(SO101JointMath.DegToRad(r[0].targetDeg), -1), 1e-4);
        }

        [Test] public void JointNames_ReturnsCopy()
        {
            var a = SO101JointMath.JointNames; a[0] = "x";
            Assert.AreEqual("shoulder_pan", SO101JointMath.JointNames[0]);
        }

        [Test] public void Hold_IgnoresInfinity()
        {
            Assert.AreEqual(50f, SO101JointMath.TimeoutTargetDeg(SO101TimeoutBehavior.Hold, 50f, double.PositiveInfinity), 1e-6f);
        }

        [Test] public void Timeout_Detection()
        {
            Assert.IsFalse(SO101JointMath.IsTimedOut(10f, -1f, 0.5f));   // まだ 1 通も来ていない
            Assert.IsFalse(SO101JointMath.IsTimedOut(10.4f, 10f, 0.5f));
            Assert.IsTrue(SO101JointMath.IsTimedOut(10.6f, 10f, 0.5f));
            Assert.IsFalse(SO101JointMath.IsTimedOut(100f, 10f, 0f));    // 0 で無効
        }

        [Test] public void Timeout_HoldUsesCurrentPosition()
        {
            Assert.AreEqual(28.6479f, SO101JointMath.TimeoutTargetDeg(SO101TimeoutBehavior.Hold, 50f, 0.5), 1e-3f);
            Assert.AreEqual(50f, SO101JointMath.TimeoutTargetDeg(SO101TimeoutBehavior.Hold, 50f, double.NaN), 1e-6f);
        }

        [Test] public void Timeout_KeepLastTargetKeepsTarget()
        {
            Assert.AreEqual(50f, SO101JointMath.TimeoutTargetDeg(SO101TimeoutBehavior.KeepLastTarget, 50f, 0.5), 1e-6f);
        }

        [TestCase("", "/joint_states", "/joint_states")]
        [TestCase("/arm", "/joint_states", "/arm/joint_states")]
        [TestCase("arm/", "joint_states", "/arm/joint_states")]
        public void ResolveTopic(string ns, string topic, string expected) { Assert.AreEqual(expected, SO101JointMath.ResolveTopic(ns, topic)); }
    }
}
