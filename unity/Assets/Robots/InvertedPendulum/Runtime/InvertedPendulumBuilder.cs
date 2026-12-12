// URDF の値から倒立台車の物理階層 (ArticulationBody) をコードで組み立てる。
// 階層: base_footprint (空) -> base_link (ルートの ArticulationBody)
//        -> left_wheel_link / right_wheel_link (回転関節), imu_link (固定関節)
using UnityEngine;

namespace Robots.InvertedPendulum
{
    public static class InvertedPendulumBuilder
    {
        public const string RobotName = "balance_bot";
        public const string BaseLinkName = "base_link";
        public const string LeftWheelName = "left_wheel_link";
        public const string RightWheelName = "right_wheel_link";
        public const string ImuLinkName = "imu_link";

        public static InvertedPendulumRobot Build()
        {
            var root = new GameObject(RobotName);
            var robot = root.AddComponent<InvertedPendulumRobot>();

            var baseGo = new GameObject(BaseLinkName);
            baseGo.transform.SetParent(root.transform, false);
            baseGo.transform.localPosition = new Vector3(0f, InvertedPendulumDimensions.BaseHeight, 0f);
            var baseBody = baseGo.AddComponent<ArticulationBody>();
            baseBody.mass = InvertedPendulumDimensions.BaseMass;
            baseBody.inertiaTensor = InvertedPendulumDimensions.BaseInertia;
            baseBody.centerOfMass = Vector3.zero;
            AddBox(baseGo, InvertedPendulumDimensions.BaseSize, withCollider: true);
            robot.baseBody = baseBody;

            robot.leftWheelBody = BuildWheel(baseGo.transform, LeftWheelName, InvertedPendulumDimensions.LeftWheelPosition);
            robot.rightWheelBody = BuildWheel(baseGo.transform, RightWheelName, InvertedPendulumDimensions.RightWheelPosition);

            var imuGo = new GameObject(ImuLinkName);
            imuGo.transform.SetParent(baseGo.transform, false);
            imuGo.transform.localPosition = InvertedPendulumDimensions.ImuPosition;
            var imuBody = imuGo.AddComponent<ArticulationBody>();
            imuBody.jointType = ArticulationJointType.FixedJoint;
            imuBody.mass = InvertedPendulumDimensions.ImuMass;
            AddBox(imuGo, InvertedPendulumDimensions.ImuSize, withCollider: true);
            robot.imuBody = imuBody;

            return robot;
        }

        static ArticulationBody BuildWheel(Transform parent, string name, Vector3 position)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.transform.localPosition = position;
            var body = go.AddComponent<ArticulationBody>();
            body.jointType = ArticulationJointType.RevoluteJoint;
            body.anchorPosition = Vector3.zero;
            body.anchorRotation = Quaternion.identity; // 関節の軸はローカル x (= 車軸)
            body.mass = InvertedPendulumDimensions.WheelMass;
            body.inertiaTensor = InvertedPendulumDimensions.WheelInertia;
            body.centerOfMass = Vector3.zero;
            body.jointFriction = InvertedPendulumDimensions.WheelJointFriction;
            body.xDrive = new ArticulationDrive
            {
                driveType = ArticulationDriveType.Velocity,
                stiffness = 0f,
                damping = 0.61f, // = 実効慣性/刻み幅(1 ms): ドライブのトルクを指令トルクに一致させる
                forceLimit = 1.0f, // 指令の最大値 0.5 の 2 倍
                targetVelocity = 0f,
            };

            // 車輪の見た目と当たり判定: 円柱メッシュを車軸 (x) 向きに倒して使う
            var geo = new GameObject("geometry");
            geo.transform.SetParent(go.transform, false);
            geo.transform.localRotation = Quaternion.Euler(0f, 0f, 90f);
            float d = 2f * InvertedPendulumDimensions.WheelRadius;
            geo.transform.localScale = new Vector3(d, InvertedPendulumDimensions.WheelWidth, d);
            var mesh = PrimitiveMesh(PrimitiveType.Cylinder);
            var filter = geo.AddComponent<MeshFilter>();
            filter.sharedMesh = mesh;
            geo.AddComponent<MeshRenderer>();
            var collider = geo.AddComponent<MeshCollider>();
            collider.sharedMesh = mesh;
            collider.convex = true;
            collider.material = CreateContactMaterial();
            return body;
        }


        // Wheel-ground contact material matching the URDF friction
        // (wheel_friction_mu = 1.0). Without it Unity's default
        // material (0.6) lets the wheels slip: the open-loop pulse
        // comparison showed the pitch response in Unity was
        // ~24x Gazebo's with the opposite sign while the wheel speed
        // response matched, i.e. the torque was not converted into
        // body translation. Tests assign the same material to their
        // ground so the pair combines to 1.0.
        public static PhysicsMaterial CreateContactMaterial()
        {
            return new PhysicsMaterial("InvertedPendulumContact")
            {
                staticFriction = 1.0f,
                dynamicFriction = 1.0f,
                frictionCombine = PhysicsMaterialCombine.Average,
                bounceCombine = PhysicsMaterialCombine.Minimum,
                bounciness = 0f,
            };
        }

        static void AddBox(GameObject go, Vector3 size, bool withCollider)
        {
            // リンク自体の scale は 1 のままにし、大きさは子オブジェクト側で付ける
            // (リンクの scale を変えると子リンクの位置まで縮んでしまうため)
            var geo = new GameObject("geometry");
            geo.transform.SetParent(go.transform, false);
            geo.transform.localScale = size;
            var filter = geo.AddComponent<MeshFilter>();
            filter.sharedMesh = PrimitiveMesh(PrimitiveType.Cube);
            geo.AddComponent<MeshRenderer>();
            if (withCollider)
            {
                var box = geo.AddComponent<BoxCollider>();
                box.size = Vector3.one;
            }
        }

        static Mesh PrimitiveMesh(PrimitiveType type)
        {
            var prim = GameObject.CreatePrimitive(type);
            var mesh = prim.GetComponent<MeshFilter>().sharedMesh;
            Object.DestroyImmediate(prim);
            return mesh;
        }
    }
}
