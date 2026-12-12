// DiffDrive の超音波センサーの幾何と値の丸め（Unity の Raycast や ROS 送信に依存しない）。
// 既定値は HC-SR04 級モジュールの代表値に合わせる（測距 0.02～4.0 m、ビーム角 約15 度）。
// 実機キットのモジュールの型番と実測が確定したら、既定値を合わせる。
// 測距はコーン近似で検出し、値はビーム軸上の距離を基本とする: コーン内に複数
// レイを sunflower 配置で散らして当たりを探し、中心軸のレイが当たればその
// 距離を、当たらない場合に限りコーン内の最短を返す（SelectRange）。軸と別方向
// のレイの距離を測距値にすると、後段が軸上の距離として配置する際にヒットが
// 反射面より手前へ系統的にずれるため。
// ROS の Range の約束に合わせ、当たらなかった場合の range は +∞ とする
// （0.0 にすると、後段の接触判定（閾値未満で接触）が常時誤動作するため）。
using System;

namespace Robots.DiffDrive
{
    public static class DiffDriveSonarMath
    {
        public const string DefaultTopic = "/sonar/front";
        public const string DefaultFrameId = "sonar_front_link";
        public const float DefaultRangeMin = 0.02f;
        public const float DefaultRangeMax = 4.0f;

        /// <summary>ビームの全角 [rad]。HC-SR04 級の約15 度。</summary>
        public const float DefaultFieldOfViewRad = 0.261799f;

        public const int DefaultRayCount = 16;
        public const float DefaultPublishRateHz = 10.0f;

        /// <summary>
        /// 測距の分散 [m^2] の既定値。Range.variance に出す。
        /// HC-SR04 級の実効精度は、データシート上の分解能（0.3 cm 級）よりも
        /// 対象面や距離の影響でばらつきが大きいため、標準偏差 0.01 m を代表値として
        /// その二乗を置く。variance の 0 は「分散不明」と解釈されるため、
        /// 既知の代表値として 0 でない値を出す。
        /// </summary>
        public const float DefaultRangeVariance = 0.0001f;
        public const float NoReturn = float.PositiveInfinity;

        // 前方3本配置の設計値（base_link 原点から [m] / [deg]）。
        // 高さと上向きの傾きは、床面反射に負けずに壁（0.8～2 m 級）を測るための
        // 幾何設計で決めた（diff-drive-robot の docs/sim-cam-sonar-mounting.md）。
        // 要点: 床面からの高さは車軸高さ 0.0335915 m と合わせて約 0.134 m になり、
        // 上向き 7 度によりコーン下端が床面と交わる距離は測距上限 4.0 m の
        // 外側（約 15 m）へ出るため、床反射は測距として返らなくなる。
        // 実機では、床面から約 0.13 m・上向き 7 度（許容差 ±2 度）を目安に
        // ブラケットで取り付ける前提で、MN6 で実機キットに合わせて最終決定する。
        public const float DefaultMountForwardM = 0.10f;
        public const float DefaultMountUpM = 0.10f;
        public const float DefaultMountSideM = 0.05f;
        // 振り角は ±45 度。±30 度では南面の壁帯への端点供給が構造的に
        // 不足した（端点が壁面ちょうどに落ちると内側列へ量子化される
        // 非対称のため）ことへの対処で、再構成の見積りでは全方向が
        // 壁再現率 80% を超える（根拠は設計文書）。
        public const float DefaultMountYawDeg = 45.0f;
        public const float DefaultMountTiltDeg = 7.0f;

        /// <summary>
        /// コーン下端のレイが床面に当たるまでの斜距離 [m]。
        /// センサーの床面からの高さ heightM・上向きの傾き tiltDeg・ビーム全角
        /// fieldOfViewRad から決まる。傾きがコーン半角以上なら床面には
        /// 当たらないため +∞ を返す。この距離が測距上限より大きければ、
        /// 床反射は測距として返らない。
        /// </summary>
        public static float FloorReturnDistanceM(float heightM, float tiltDeg, float fieldOfViewRad)
        {
            if (!IsFinite(heightM) || heightM <= 0.0f || !IsFinite(tiltDeg)
                || !IsFinite(fieldOfViewRad) || fieldOfViewRad <= 0.0f)
                return NoReturn;
            double depressionRad = fieldOfViewRad * 0.5 - tiltDeg * Math.PI / 180.0;
            if (depressionRad <= 0.0)
                return NoReturn;
            return (float)(heightM / Math.Sin(depressionRad));
        }

        /// <summary>
        /// コーン内の index 番目のレイの Unity ローカル方向（+Z 前方 / +Y 上 / -X 左）。
        /// コーン断面の円盤内に sunflower 配置で散らす決定的な並びで、正規化して返す。
        /// </summary>
        public static void ConeDirection(int index, int rayCount, float fieldOfViewRad,
            out float x, out float y, out float z)
        {
            x = 0.0f;
            y = 0.0f;
            z = 1.0f;
            if (rayCount <= 0 || index < 0 || index >= rayCount || !IsFinite(fieldOfViewRad) || fieldOfViewRad <= 0.0f)
                return;

            double halfTan = Math.Tan(fieldOfViewRad * 0.5);
            double fraction = (index + 0.5) / rayCount;
            double radius = Math.Sqrt(fraction) * halfTan;
            double theta = index * 2.399963229728653; // 黄金角 [rad]
            double dx = radius * Math.Cos(theta);
            double dy = radius * Math.Sin(theta);
            double length = Math.Sqrt(dx * dx + dy * dy + 1.0);
            x = (float)(dx / length);
            y = (float)(dy / length);
            z = (float)(1.0 / length);
        }

        /// <summary>1本のレイの当たりを Range の値の候補にする。当たりでなければ +∞。</summary>
        public static float SanitizeRange(bool hit, float distance, float rangeMax)
        {
            if (!hit || !IsFinite(distance) || distance < 0.0f || !IsFinite(rangeMax) || distance > rangeMax)
                return NoReturn;
            return distance;
        }

        /// <summary>
        /// コーン内の全レイの候補から測距を決める（最短の有限値）。
        /// 有効な当たりが1つも無ければ +∞。range_min より近い当たりも、実測として
        /// そのまま返す（接触判定の閾値 0.05 m は range_min 0.02 m より大きい）。
        /// </summary>
        public static float ReduceRange(float[] candidateRanges)
        {
            float best = NoReturn;
            if (candidateRanges == null)
                return best;
            for (int i = 0; i < candidateRanges.Length; i++)
            {
                float d = candidateRanges[i];
                if (IsFinite(d) && d >= 0.0f && d < best)
                    best = d;
            }
            return best;
        }

        /// <summary>
        /// 測距値を決める。中心軸のレイの距離が有限ならそれを返し、軸上に
        /// 当たりが無い場合に限りコーン内の最短（ReduceRange の結果）を返す。
        /// 測距値は後段でビーム軸上の距離として扱われる（占有格子へのヒット
        /// 配置や接触判定）ため、軸と別方向のレイの距離をそのまま返すと、
        /// ヒットの位置が反射面より手前に系統的にずれる。コーンは「軸上に
        /// 無い障害物の検知」のために残す。
        /// </summary>
        public static float SelectRange(float axisRange, float coneRange)
        {
            if (IsFinite(axisRange) && axisRange >= 0.0f)
                return axisRange;
            return coneRange;
        }

        public static bool IsValidConfiguration(
            float rangeMin, float rangeMax, float fieldOfViewRad, int rayCount, float publishRateHz,
            float rangeVariance)
        {
            return IsFinite(rangeMin) && IsFinite(rangeMax)
                   && rangeMin >= 0.0f && rangeMax > rangeMin
                   && IsFinite(fieldOfViewRad) && fieldOfViewRad > 0.0f && fieldOfViewRad < (float)Math.PI
                   && rayCount >= 1
                   && IsFinite(publishRateHz) && publishRateHz > 0.0f
                   && IsFinite(rangeVariance) && rangeVariance >= 0.0f;
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }
    }
}
