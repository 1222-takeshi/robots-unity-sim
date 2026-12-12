// ホイールダック風統合シーンの配置の正本。
// 値は最小統合試行（2026-12-04）で確定した実寸をそのまま写したもの。
// 掴み位置の幾何（ピックゾーンと対象物の位置）は W4 プローブの前提に
// なっているため、変える場合はプローブ結果との対応を確認すること。
// 寸法の単位はすべて m、質量は kg。
using UnityEngine;

namespace Robots.WheelDuck
{
    public static class WheelDuckLayout
    {
        public const string PropsRootName = "WheelDuckProps";
        public const string ArmObjectName = "SO101_OnDeck";
        public const string TrayName = "CargoTray";

        // アーム搭載：デッキ後部（-z 側）、到達域が車両左側（-x）へ向く。
        public const float ArmDeckOffsetZ = -0.048f;
        public const float ArmYawDegrees = -90f;

        // 荷台トレイ：デッキ前部（+z 側）。壁の位置はトレイ中心からの相対。
        public const float TrayDeckOffsetZ = 0.055f;
        public static readonly Vector3 TrayFloorSize = new Vector3(0.13f, 0.004f, 0.07f);
        public static readonly Vector3 TrayWallXSize = new Vector3(0.004f, 0.02f, 0.07f);
        public static readonly Vector3 TrayWallZSize = new Vector3(0.13f, 0.02f, 0.004f);
        public const float TrayWallXOffset = 0.063f;
        public const float TrayWallZOffset = 0.033f;
        public const float TrayWallCenterY = 0.012f;
        public static readonly Color TrayColor = new Color(0.9f, 0.6f, 0.1f);

        // ピックゾーン（車両左側の床）とプレースゾーン（車両右側の床）。
        // 位置は車体位置（床面）からのオフセット。
        public static readonly Vector3 PickZoneOffset = new Vector3(-0.26f, 0.0025f, 0f);
        public static readonly Vector3 PickZoneSize = new Vector3(0.34f, 0.005f, 0.36f);
        public static readonly Color PickZoneColor = new Color(0.35f, 0.35f, 0.38f);
        public static readonly Vector3 PlaceZoneOffset = new Vector3(0.27f, 0.0025f, 0f);
        public static readonly Vector3 PlaceZoneSize = new Vector3(0.30f, 0.005f, 0.30f);
        public static readonly Color PlaceZoneColor = new Color(0.3f, 0.42f, 0.36f);

        // 把持対象物の質量（全種共通）。
        public const float PickObjectMass = 0.05f;

        public static readonly PickObjectDef[] PickObjects =
        {
            PickObjectDef.Cube("PickObject_Cube30", -0.25f, -0.10f, 0.030f, new Color(0.85f, 0.25f, 0.2f)),
            PickObjectDef.Cube("PickObject_Cube40", -0.28f, 0.03f, 0.040f, new Color(0.2f, 0.6f, 0.85f)),
            PickObjectDef.Cube("PickObject_Cube50", -0.22f, 0.11f, 0.050f, new Color(0.3f, 0.75f, 0.35f)),
            PickObjectDef.Cylinder("PickObject_CylinderD32H64", -0.31f, -0.03f, 0.032f, 0.064f, new Color(0.9f, 0.8f, 0.2f)),
            PickObjectDef.Sphere("PickObject_SphereD40", -0.19f, 0.05f, 0.040f, new Color(0.7f, 0.4f, 0.85f)),
        };
    }

    /// <summary>
    /// 把持対象物1種の定義。Offset は車体位置（床面）からのオフセットで、
    /// y は対象物が床（y=0）に接する高さになるよう形状ごとに決める。
    /// Scale は Unity プリミティブへそのまま渡す値。
    /// </summary>
    public readonly struct PickObjectDef
    {
        public readonly string Name;
        public readonly PrimitiveType Shape;
        public readonly Vector3 Offset;
        public readonly Vector3 Scale;
        public readonly Color Color;

        PickObjectDef(string name, PrimitiveType shape, Vector3 offset, Vector3 scale, Color color)
        {
            Name = name;
            Shape = shape;
            Offset = offset;
            Scale = scale;
            Color = color;
        }

        public static PickObjectDef Cube(string name, float x, float z, float size, Color color)
        {
            return new PickObjectDef(name, PrimitiveType.Cube,
                new Vector3(x, size * 0.5f, z), Vector3.one * size, color);
        }

        public static PickObjectDef Cylinder(string name, float x, float z, float diameter, float height, Color color)
        {
            // Unity の Cylinder プリミティブは直径 1・高さ 2 のため、
            // 高さは scale.y = height / 2 で与える（直径は scale.x/z がそのまま効く）。
            return new PickObjectDef(name, PrimitiveType.Cylinder,
                new Vector3(x, height * 0.5f, z), new Vector3(diameter, height * 0.5f, diameter), color);
        }

        public static PickObjectDef Sphere(string name, float x, float z, float diameter, Color color)
        {
            return new PickObjectDef(name, PrimitiveType.Sphere,
                new Vector3(x, diameter * 0.5f, z), Vector3.one * diameter, color);
        }
    }
}
