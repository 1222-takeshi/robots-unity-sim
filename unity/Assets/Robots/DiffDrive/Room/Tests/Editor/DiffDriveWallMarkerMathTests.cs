using System.Collections.Generic;
using NUnit.Framework;
using Robots.DiffDrive.Room;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveWallMarkerMathTests
    {
        const float InnerHalf = 2.0f;

        [Test]
        public void PlacementsAreTwelveAndUnique()
        {
            var seen = new HashSet<Vector3>();
            for (int i = 0; i < DiffDriveWallMarkerMath.MarkerCount; i++)
            {
                DiffDriveWallMarkerMath.Placement(i, InnerHalf,
                    out Vector3 position, out _);
                Assert.IsTrue(seen.Add(position), $"duplicate placement {position}");
            }
            Assert.AreEqual(12, DiffDriveWallMarkerMath.MarkerCount);
            Assert.AreEqual(12, seen.Count);
        }

        [Test]
        public void PlacementsSitOnWallFacesAtMarkerHeight()
        {
            float face = InnerHalf - DiffDriveWallMarkerMath.FaceOffsetM;
            for (int i = 0; i < DiffDriveWallMarkerMath.MarkerCount; i++)
            {
                DiffDriveWallMarkerMath.Placement(i, InnerHalf,
                    out Vector3 position, out _);
                Assert.AreEqual(DiffDriveWallMarkerMath.CenterHeightM,
                    position.y, 1e-6f);
                bool onX = Mathf.Abs(Mathf.Abs(position.x) - face) < 1e-6f;
                bool onZ = Mathf.Abs(Mathf.Abs(position.z) - face) < 1e-6f;
                Assert.IsTrue(onX ^ onZ,
                    $"marker {i} at {position} is not on exactly one wall face");
                float along = onX ? position.z : position.x;
                Assert.LessOrEqual(Mathf.Abs(along), 1.2f + 1e-6f);
            }
        }

        [Test]
        public void PlacementsFaceIntoTheRoom()
        {
            for (int i = 0; i < DiffDriveWallMarkerMath.MarkerCount; i++)
            {
                DiffDriveWallMarkerMath.Placement(i, InnerHalf,
                    out Vector3 position, out float yawDeg);
                Vector3 forward = Quaternion.Euler(0f, yawDeg, 0f) * Vector3.forward;
                // 壁の外向き法線は、その壁が載る軸方向（中心からの方向ではない）
                Vector3 outward = Mathf.Abs(position.x) > Mathf.Abs(position.z)
                    ? new Vector3(Mathf.Sign(position.x), 0f, 0f)
                    : new Vector3(0f, 0f, Mathf.Sign(position.z));
                Assert.Less(Vector3.Dot(forward, outward), -0.99f,
                    $"marker {i} does not face into the room");
            }
        }

        [Test]
        public void PatternsArePairwiseDistinct()
        {
            var patterns = new HashSet<string>();
            for (int i = 0; i < DiffDriveWallMarkerMath.MarkerCount; i++)
            {
                var bits = new System.Text.StringBuilder();
                for (int r = 0; r < DiffDriveWallMarkerMath.PatternCells; r++)
                    for (int c = 0; c < DiffDriveWallMarkerMath.PatternCells; c++)
                        bits.Append(DiffDriveWallMarkerMath.PatternBit(i, r, c) ? '1' : '0');
                Assert.IsTrue(patterns.Add(bits.ToString()),
                    $"pattern of marker {i} duplicates another marker");
            }
        }

        [Test]
        public void PatternsMixBlackAndWhiteCells()
        {
            for (int i = 0; i < DiffDriveWallMarkerMath.MarkerCount; i++)
            {
                int black = 0;
                for (int r = 0; r < DiffDriveWallMarkerMath.PatternCells; r++)
                    for (int c = 0; c < DiffDriveWallMarkerMath.PatternCells; c++)
                        if (DiffDriveWallMarkerMath.PatternBit(i, r, c)) black++;
                Assert.Greater(black, 0, $"marker {i} pattern is all white");
                Assert.Less(black, DiffDriveWallMarkerMath.PatternCells
                    * DiffDriveWallMarkerMath.PatternCells,
                    $"marker {i} pattern is all black");
            }
        }

        [Test]
        public void BorderCellsAreAlwaysBlack()
        {
            int n = DiffDriveWallMarkerMath.TextureCells;
            for (int i = 0; i < DiffDriveWallMarkerMath.MarkerCount; i++)
            {
                for (int k = 0; k < n; k++)
                {
                    Assert.IsTrue(DiffDriveWallMarkerMath.IsBlackCell(i, 0, k));
                    Assert.IsTrue(DiffDriveWallMarkerMath.IsBlackCell(i, n - 1, k));
                    Assert.IsTrue(DiffDriveWallMarkerMath.IsBlackCell(i, k, 0));
                    Assert.IsTrue(DiffDriveWallMarkerMath.IsBlackCell(i, k, n - 1));
                }
            }
        }
    }
}
