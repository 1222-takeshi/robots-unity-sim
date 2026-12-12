// 生成した倒立台車への参照をまとめるコンポーネント。
using UnityEngine;

namespace Robots.InvertedPendulum
{
    public class InvertedPendulumRobot : MonoBehaviour
    {
        public ArticulationBody baseBody;
        public ArticulationBody leftWheelBody;
        public ArticulationBody rightWheelBody;
        public ArticulationBody imuBody;
    }
}
