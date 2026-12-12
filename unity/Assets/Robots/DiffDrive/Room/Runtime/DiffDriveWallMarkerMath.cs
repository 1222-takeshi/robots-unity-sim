// 壁面マーカーの配置と模様を決める純粋関数群。
// Sim Cam の地図化検証（diff-drive-robot 側）で、素の壁だけでは
// カメラの特徴が足りずループ閉じ込みが発火しなかったため、環境側の対策
// として壁の内面に AprilTag 風の白黒模様を置く。模様は検出器で読む前提
// ではなく、視覚特徴を増やすためのもので、配置とビット列は index から
// 決定的に決まる（再現性のため乱数シードに時刻を使わない）。
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    public static class DiffDriveWallMarkerMath
    {
        public const int WallCount = 4;
        public const int MarkersPerWall = 3;
        public const int MarkerCount = WallCount * MarkersPerWall;

        /// <summary>内側のビット格子の一辺（セル数）。</summary>
        public const int PatternCells = 6;

        /// <summary>黒枠を含めたテクスチャ格子の一辺（セル数）。</summary>
        public const int TextureCells = PatternCells + 2;

        /// <summary>マーカーの一辺 [m]。</summary>
        public const float MarkerSizeM = 0.5f;

        /// <summary>マーカー中心の高さ [m]。壁高 1 m の範囲で、車載カメラ
        /// （高さ約 0.08 m、上向きでない水平視）の画角に入りやすい高さ。</summary>
        public const float CenterHeightM = 0.35f;

        /// <summary>壁の内面から部屋側へ浮かせる量 [m]（z-fighting 回避）。</summary>
        public const float FaceOffsetM = 0.01f;

        static readonly float[] AlongOffsetsM = { -1.2f, 0f, 1.2f };

        /// <summary>
        /// index 番のマーカーの Unity ワールド位置と向き（Y 回転 [deg]）を返す。
        /// 壁の順序は 0=北（+Z）・1=東（+X）・2=南（-Z）・3=西（-X）で、
        /// 各壁に沿って -1.2 / 0 / +1.2 m の3枚を置く。innerHalf は壁内面の
        /// 中心からの距離 [m]（既定の部屋では 2.0）。
        /// </summary>
        public static void Placement(int index, float innerHalf,
            out Vector3 position, out float yawDeg)
        {
            int wall = index / MarkersPerWall;
            float along = AlongOffsetsM[index % MarkersPerWall];
            float face = innerHalf - FaceOffsetM;
            switch (wall)
            {
                case 0: // 北壁（z=+face）、部屋側（-Z）を向く
                    position = new Vector3(along, CenterHeightM, face);
                    yawDeg = 180f;
                    break;
                case 1: // 東壁（x=+face）、部屋側（-X）を向く
                    position = new Vector3(face, CenterHeightM, along);
                    yawDeg = -90f;
                    break;
                case 2: // 南壁（z=-face）、部屋側（+Z）を向く
                    position = new Vector3(along, CenterHeightM, -face);
                    yawDeg = 0f;
                    break;
                default: // 西壁（x=-face）、部屋側（+X）を向く
                    position = new Vector3(-face, CenterHeightM, along);
                    yawDeg = 90f;
                    break;
            }
        }

        /// <summary>内側ビット格子（6x6）のビット。index ごとに異なる模様になる。</summary>
        public static bool PatternBit(int index, int row, int col)
        {
            uint h = (uint)(index * (PatternCells * PatternCells)
                            + row * PatternCells + col + 1) * 0x9E3779B1u;
            h ^= h >> 16;
            h *= 0x21F0AAADu;
            h ^= h >> 15;
            h *= 0x735A2D97u;
            h ^= h >> 15;
            return (h & 1u) == 1u;
        }

        /// <summary>
        /// テクスチャ格子（8x8）のセルが黒かどうか。最外周はタグの黒枠として
        /// 常に黒、内側は PatternBit に従う。
        /// </summary>
        public static bool IsBlackCell(int index, int cellRow, int cellCol)
        {
            if (cellRow == 0 || cellCol == 0
                || cellRow == TextureCells - 1 || cellCol == TextureCells - 1)
                return true;
            return PatternBit(index, cellRow - 1, cellCol - 1);
        }
    }
}
