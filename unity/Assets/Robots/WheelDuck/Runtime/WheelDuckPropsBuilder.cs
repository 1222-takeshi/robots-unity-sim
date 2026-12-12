// 荷台トレイ・ピックゾーン（対象物）・プレースゾーンをコードから作る。
// 配置は WheelDuckLayout が正本。生成物は WheelDuckProps というルートの
// 下にまとめ、統合シーンの生成（Editor）と EditMode テストの両方から
// 同じ形で使えるようにする。アームの搭載は Prefab の実体化が要るため
// Editor 側（WheelDuckSceneSetup）が担う。
using UnityEngine;

namespace Robots.WheelDuck
{
    public static class WheelDuckPropsBuilder
    {
        /// <summary>
        /// 車体位置とデッキ上面の高さから小物一式を生成し、ルートを返す。
        /// ゾーンと対象物は床（y=0）を基準に車体位置の x/z へ置く。
        /// </summary>
        public static GameObject Build(Vector3 vehiclePosition, float deckTopY)
        {
            var root = new GameObject(WheelDuckLayout.PropsRootName);

            var deckCenter = new Vector3(vehiclePosition.x, deckTopY, vehiclePosition.z);
            BuildTray(root.transform, deckCenter);

            var origin = new Vector3(vehiclePosition.x, 0f, vehiclePosition.z);
            CreateBox(root.transform, "PickZoneMat",
                origin + WheelDuckLayout.PickZoneOffset,
                WheelDuckLayout.PickZoneSize, WheelDuckLayout.PickZoneColor);
            foreach (var def in WheelDuckLayout.PickObjects)
                CreatePickObject(root.transform, def, origin);
            CreateBox(root.transform, "PlaceZoneMat",
                origin + WheelDuckLayout.PlaceZoneOffset,
                WheelDuckLayout.PlaceZoneSize, WheelDuckLayout.PlaceZoneColor);
            return root;
        }

        static void BuildTray(Transform parent, Vector3 deckCenter)
        {
            var tray = new GameObject(WheelDuckLayout.TrayName);
            tray.transform.SetParent(parent, false);
            tray.transform.position = deckCenter + new Vector3(0f, 0f, WheelDuckLayout.TrayDeckOffsetZ);

            CreateBox(tray.transform, "TrayFloor", Vector3.zero,
                WheelDuckLayout.TrayFloorSize, WheelDuckLayout.TrayColor);
            CreateBox(tray.transform, "TrayWallL",
                new Vector3(-WheelDuckLayout.TrayWallXOffset, WheelDuckLayout.TrayWallCenterY, 0f),
                WheelDuckLayout.TrayWallXSize, WheelDuckLayout.TrayColor);
            CreateBox(tray.transform, "TrayWallR",
                new Vector3(WheelDuckLayout.TrayWallXOffset, WheelDuckLayout.TrayWallCenterY, 0f),
                WheelDuckLayout.TrayWallXSize, WheelDuckLayout.TrayColor);
            CreateBox(tray.transform, "TrayWallF",
                new Vector3(0f, WheelDuckLayout.TrayWallCenterY, WheelDuckLayout.TrayWallZOffset),
                WheelDuckLayout.TrayWallZSize, WheelDuckLayout.TrayColor);
        }

        static void CreatePickObject(Transform parent, PickObjectDef def, Vector3 origin)
        {
            var go = GameObject.CreatePrimitive(def.Shape);
            go.name = def.Name;
            go.transform.SetParent(parent, false);
            // 親ルートは原点にあるため、局所位置がそのまま世界位置になる。
            go.transform.localPosition = origin + def.Offset;
            go.transform.localScale = def.Scale;
            var body = go.AddComponent<Rigidbody>();
            body.mass = WheelDuckLayout.PickObjectMass;
            Paint(go, def.Color);
        }

        static GameObject CreateBox(Transform parent, string name, Vector3 localPosition, Vector3 size, Color color)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = localPosition;
            go.transform.localScale = size;
            Paint(go, color);
            return go;
        }

        static void Paint(GameObject go, Color color)
        {
            var renderer = go.GetComponent<Renderer>();
            if (renderer == null) return;
            var material = new Material(Shader.Find("Standard"));
            material.color = color;
            renderer.sharedMaterial = material;
        }
    }
}
