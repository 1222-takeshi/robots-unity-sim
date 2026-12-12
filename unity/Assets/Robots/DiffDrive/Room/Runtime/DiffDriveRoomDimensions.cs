// 最小の室内コースをコードから再現するための寸法。
// 実在の部屋を測った値ではないため、BuilderDefaults はシーン構築用の
// 既定値として扱い、実環境へ合わせるときはこの構造体を変更する。
using System;
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    [Serializable]
    public struct DiffDriveRoomDimensions
    {
        [Tooltip("壁の内面同士の幅 [m] (Unity x)")]
        public float innerWidth;
        [Tooltip("壁の内面同士の奥行き [m] (Unity z)")]
        public float innerDepth;
        [Tooltip("壁の高さ [m]")]
        public float wallHeight;
        [Tooltip("壁の厚さ [m]")]
        public float wallThickness;
        [Tooltip("床の厚さ [m]。床の上面は y=0")]
        public float floorThickness;
        [Tooltip("四隅マーカーの一辺 [m]")]
        public float markerWidth;
        [Tooltip("四隅マーカーの高さ [m]")]
        public float markerHeight;

        public static DiffDriveRoomDimensions BuilderDefaults => new DiffDriveRoomDimensions
        {
            innerWidth = 4f,
            innerDepth = 4f,
            wallHeight = 1f,
            wallThickness = 0.05f,
            floorThickness = 0.05f,
            markerWidth = 0.08f,
            markerHeight = 0.3f,
        };

        public float OuterWidth => innerWidth + wallThickness * 2f;
        public float OuterDepth => innerDepth + wallThickness * 2f;

        public bool TryValidate(out string error)
        {
            if (!IsPositiveFinite(innerWidth)) { error = "innerWidth は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(innerDepth)) { error = "innerDepth は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(wallHeight)) { error = "wallHeight は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(wallThickness)) { error = "wallThickness は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(floorThickness)) { error = "floorThickness は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(markerWidth)) { error = "markerWidth は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(markerHeight)) { error = "markerHeight は正の有限値が必要です"; return false; }
            if (markerWidth >= innerWidth || markerWidth >= innerDepth) { error = "markerWidth が部屋の内寸に対して大きすぎます"; return false; }
            if (markerHeight > wallHeight) { error = "markerHeight が wallHeight より大きいです"; return false; }
            error = null;
            return true;
        }

        static bool IsPositiveFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value) && value > 0f;
        }
    }
}
