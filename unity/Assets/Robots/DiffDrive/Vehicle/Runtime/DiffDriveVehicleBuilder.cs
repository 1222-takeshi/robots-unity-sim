// URDF 相当の階層をコードから作る。シーンへ手作業で置いた形状に依存せず、
// Editor の Setup と EditMode テストが同じ生成結果を使えるようにする。
using System;
using UnityEngine;

namespace Robots.DiffDrive.Vehicle
{
    public static class DiffDriveVehicleBuilder
    {
        public const string RootName = "base_link";
        public const string LeftWheelName = "left_wheel";
        public const string RightWheelName = "right_wheel";
        public const string CasterName = "caster";
        public const string BaseFootprintName = "base_footprint";
        public const string ImuLinkName = "imu_link";
        public const string LaserFrameName = "laser_frame";

        static readonly Color ChassisColor = new Color(0.2f, 0.2f, 0.8f, 1f);
        static readonly Color WheelColor = new Color(0.1f, 0.1f, 0.1f, 1f);
        static readonly Color CasterColor = new Color(0.5f, 0.5f, 0.5f, 1f);
        static readonly Color MarkerColor = new Color(1f, 0.75f, 0.1f, 1f);

        public static DiffDriveVehicle Build(DiffDriveVehicleDimensions dimensions, Transform parent = null)
        {
            if (!dimensions.TryValidate(out string error))
                throw new ArgumentException(error, nameof(dimensions));

            var root = new GameObject(RootName);
            root.transform.SetParent(parent, false);
            root.transform.localPosition = new Vector3(0f, dimensions.WheelRadius, 0f);
            root.transform.localRotation = Quaternion.identity;
            root.transform.localScale = Vector3.one;

            CreateCube("Chassis", root.transform, Vector3.zero, dimensions.ChassisSizeUnity, ChassisColor);

            DiffDriveWheel leftWheel = CreateWheel(LeftWheelName, dimensions.LeftWheelPosition, dimensions);
            leftWheel.transform.SetParent(root.transform, false);
            DiffDriveWheel rightWheel = CreateWheel(RightWheelName, dimensions.RightWheelPosition, dimensions);
            rightWheel.transform.SetParent(root.transform, false);

            GameObject caster = CreateSphere(CasterName, root.transform, dimensions.CasterPosition,
                dimensions.casterRadius * 2f, CasterColor);
            caster.transform.localScale = Vector3.one * dimensions.casterRadius * 2f;

            Transform footprint = CreateFrame(BaseFootprintName, root.transform, dimensions.BaseFootprintPosition);
            Transform imu = CreateFrame(ImuLinkName, root.transform, dimensions.ImuPosition);
            Transform laser = CreateFrame(LaserFrameName, root.transform, dimensions.LaserPosition);
            CreateCube("FrameMarker", laser, Vector3.zero, Vector3.one * 0.012f, MarkerColor, false);

            var vehicle = root.AddComponent<DiffDriveVehicle>();
            vehicle.Configure(dimensions, leftWheel, rightWheel, footprint, imu, laser);
            return vehicle;
        }

        static DiffDriveWheel CreateWheel(string name, Vector3 position, DiffDriveVehicleDimensions dimensions)
        {
            var wheelObject = new GameObject(name);
            wheelObject.transform.localPosition = position;

            var visual = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            visual.name = "WheelVisual";
            visual.transform.SetParent(wheelObject.transform, false);
            visual.transform.localRotation = Quaternion.Euler(0f, 0f, 90f);
            visual.transform.localScale = new Vector3(
                dimensions.wheelDiameter,
                dimensions.wheelWidth,
                dimensions.wheelDiameter);
            SetColor(visual, WheelColor);
            RemoveCollider(visual);

            var marker = CreateCube("TreadMarker", wheelObject.transform,
                new Vector3(0f, dimensions.WheelRadius * 0.62f, 0f),
                new Vector3(dimensions.wheelWidth + 0.002f, dimensions.WheelRadius * 0.34f, dimensions.WheelRadius * 0.22f),
                MarkerColor, false);
            marker.transform.localPosition = new Vector3(0f, dimensions.WheelRadius * 0.62f, 0f);

            var contact = wheelObject.AddComponent<SphereCollider>();
            contact.radius = dimensions.WheelRadius;
            contact.center = Vector3.zero;

            var wheel = wheelObject.AddComponent<DiffDriveWheel>();
            wheel.Configure(wheelObject.transform, dimensions.WheelRadius);
            return wheel;
        }

        static Transform CreateFrame(string name, Transform parent, Vector3 localPosition)
        {
            var frame = new GameObject(name);
            frame.transform.SetParent(parent, false);
            frame.transform.localPosition = localPosition;
            frame.transform.localRotation = Quaternion.identity;
            frame.transform.localScale = Vector3.one;
            return frame.transform;
        }

        static GameObject CreateCube(
            string name,
            Transform parent,
            Vector3 localPosition,
            Vector3 size,
            Color color,
            bool keepCollider = true)
        {
            var cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
            cube.name = name;
            cube.transform.SetParent(parent, false);
            cube.transform.localPosition = localPosition;
            cube.transform.localScale = size;
            SetColor(cube, color);
            if (!keepCollider) RemoveCollider(cube);
            return cube;
        }

        static GameObject CreateSphere(
            string name,
            Transform parent,
            Vector3 localPosition,
            float diameter,
            Color color)
        {
            var sphere = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            sphere.name = name;
            sphere.transform.SetParent(parent, false);
            sphere.transform.localPosition = localPosition;
            sphere.transform.localScale = Vector3.one * diameter;
            SetColor(sphere, color);
            return sphere;
        }

        static void SetColor(GameObject target, Color color)
        {
            var renderer = target.GetComponent<Renderer>();
            if (renderer == null) return;
            var material = new Material(Shader.Find("Standard"));
            material.color = color;
            renderer.sharedMaterial = material;
        }

        static void RemoveCollider(GameObject target)
        {
            var collider = target.GetComponent<Collider>();
            if (collider == null) return;
            if (Application.isPlaying) UnityEngine.Object.Destroy(collider);
            else UnityEngine.Object.DestroyImmediate(collider);
        }
    }
}
