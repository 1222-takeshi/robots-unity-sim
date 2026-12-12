// 壁面マーカーをシーンに生成するコンポーネント。
// 配置と模様は DiffDriveWallMarkerMath が決め、テクスチャは実行時に
// 手続き生成する（アセット化しないので、模様の変更はコードだけで完結する）。
// 部屋そのもの（DiffDriveRoomBuilder）には手を入れないため、この
// コンポーネントを付けた GameObject をシーンから外せば素の部屋に戻る。
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    public sealed class DiffDriveWallMarkers : MonoBehaviour
    {
        const int TexturePixels = 128;

        void Awake()
        {
            var defaults = DiffDriveRoomDimensions.BuilderDefaults;
            float innerHalf = Mathf.Min(defaults.innerWidth, defaults.innerDepth) * 0.5f;
            for (int i = 0; i < DiffDriveWallMarkerMath.MarkerCount; i++)
            {
                DiffDriveWallMarkerMath.Placement(i, innerHalf,
                    out Vector3 position, out float yawDeg);
                // 薄い直方体にする（Quad は片面のみで、向きの取り違えで
                // 見えなくなる事故を避ける。部屋のランドマークと同じ流儀）
                var quad = GameObject.CreatePrimitive(PrimitiveType.Cube);
                quad.name = $"WallMarker_{i:00}";
                quad.transform.SetParent(transform, false);
                quad.transform.position = position;
                quad.transform.rotation = Quaternion.Euler(0f, yawDeg, 0f);
                quad.transform.localScale = new Vector3(
                    DiffDriveWallMarkerMath.MarkerSizeM,
                    DiffDriveWallMarkerMath.MarkerSizeM, 0.01f);
                var renderer = quad.GetComponent<Renderer>();
                if (renderer != null)
                {
                    var material = new Material(Shader.Find("Standard"));
                    material.mainTexture = CreateTexture(i);
                    renderer.sharedMaterial = material;
                }
            }
            Debug.Log($"[DiffDrive] wall markers placed: {DiffDriveWallMarkerMath.MarkerCount}");
        }

        static Texture2D CreateTexture(int index)
        {
            int cells = DiffDriveWallMarkerMath.TextureCells;
            int cellPixels = TexturePixels / cells;
            var texture = new Texture2D(TexturePixels, TexturePixels,
                TextureFormat.RGB24, true);
            var pixels = new Color32[TexturePixels * TexturePixels];
            for (int cellRow = 0; cellRow < cells; cellRow++)
            {
                for (int cellCol = 0; cellCol < cells; cellCol++)
                {
                    // テクスチャの v は下向きに行が増える。模様の行方向と
                    // 見た目が一致するよう、行は上下反転して塗る。
                    bool black = DiffDriveWallMarkerMath.IsBlackCell(
                        index, cells - 1 - cellRow, cellCol);
                    var color = black
                        ? new Color32(0, 0, 0, 255)
                        : new Color32(255, 255, 255, 255);
                    for (int y = 0; y < cellPixels; y++)
                    {
                        for (int x = 0; x < cellPixels; x++)
                        {
                            pixels[(cellRow * cellPixels + y) * TexturePixels
                                   + cellCol * cellPixels + x] = color;
                        }
                    }
                }
            }
            texture.SetPixels32(pixels);
            texture.Apply(true);
            return texture;
        }
    }
}
