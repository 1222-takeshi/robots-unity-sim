// Release decision for the Unity startup fixture
// (milestone 5). Mirrors the Gazebo release procedure: detach only after the
// controller reports ACTIVE with gate_reason active_control on consecutive
// polls, the held pitch is within tolerance, and the held gyro has been
// quiet — the same gyro rule as the Gazebo-side countermeasure in
// the inverted_pendulum project (trailing 0.5 s, |gyro| <= 0.05 rad/s).
// Pure logic, EditMode-tested; the MonoBehaviour lives in
// InvertedPendulumStartupFixture.
using System;
using System.Collections.Generic;

namespace Robots.InvertedPendulum
{
    public sealed class ReleaseDecider
    {
        public double PitchThreshold = 0.05;
        public double GyroThreshold = 0.05;
        public double GyroWindow = 0.5;
        public int RequiredPolls = 2;

        private readonly List<(double t, double gyro)> _gyro = new List<(double, double)>();
        private int _consecutiveActive;
        private double _lastPitch = double.NaN;

        public double LastPitch => _lastPitch;
        public int ConsecutiveActive => _consecutiveActive;

        public void FeedDiagnostics(string controlState, string gateReason, double signedPitch)
        {
            if (controlState == "ACTIVE" && gateReason == "active_control")
            {
                _consecutiveActive++;
            }
            else
            {
                _consecutiveActive = 0;
            }
            _lastPitch = signedPitch;
        }

        public void FeedGyro(double t, double gyroY)
        {
            _gyro.Add((t, gyroY));
            while (_gyro.Count > 0 && _gyro[0].t < t - 10.0)
            {
                _gyro.RemoveAt(0);
            }
        }

        public bool ShouldRelease
        {
            get
            {
                if (_consecutiveActive < RequiredPolls)
                {
                    return false;
                }
                if (double.IsNaN(_lastPitch) || Math.Abs(_lastPitch) > PitchThreshold)
                {
                    return false;
                }
                if (_gyro.Count == 0)
                {
                    return false;
                }
                double tLast = _gyro[_gyro.Count - 1].t;
                if (tLast - _gyro[0].t < GyroWindow)
                {
                    return false;
                }
                double peak = 0.0;
                foreach (var (t, g) in _gyro)
                {
                    if (t >= tLast - GyroWindow)
                    {
                        peak = Math.Max(peak, Math.Abs(g));
                    }
                }
                return peak <= GyroThreshold;
            }
        }

        /// <summary>Extract control_state / gate_reason / signed_pitch from one
        /// diagnostic status' key-values. Returns false when any is missing or
        /// the pitch does not parse.</summary>
        public static bool TryParseStatus(IEnumerable<KeyValuePair<string, string>> values,
            out string controlState, out string gateReason, out double signedPitch)
        {
            controlState = null;
            gateReason = null;
            signedPitch = double.NaN;
            foreach (var kv in values)
            {
                if (kv.Key == "control_state")
                {
                    controlState = kv.Value;
                }
                else if (kv.Key == "gate_reason")
                {
                    gateReason = kv.Value;
                }
                else if (kv.Key == "signed_pitch")
                {
                    double.TryParse(kv.Value, System.Globalization.NumberStyles.Float,
                        System.Globalization.CultureInfo.InvariantCulture, out signedPitch);
                }
            }
            return controlState != null && gateReason != null && !double.IsNaN(signedPitch);
        }
    }
}
