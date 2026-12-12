// Q-8: 生成モデル（プレハブ）の衝突形状が URDF の collision 形状と一致することの
// EditMode テスト。
//
// 干渉検査（tools/sim2real/check_quadruped_interference.py）は URDF を正として掛ける。
// プレハブは QuadrupedModelBuilder が URDF から生成するため、ここで各リンクの
// BoxCollider のサイズが URDF の box サイズ（ROS -> Unity 変換 (y, z, x)）と一致する
// ことを固定し、URDF への検査結果が生成モデルへ及ぶことを担保する。
//
// コライダの中心位置はビルダー内部のアンカー座標系の補正（関節軸を +X に向ける回転の
// 逆変換）を含むため、ここでは見ない。リンク内の配置は、ゼロ姿勢の足位置
// （QuadrupedModelTests.ZeroPoseFootPositionsMatchUrdf）と慣性
// （同 InertiaMatchesUrdf）のテストが既に見ている。
//
// プレハブ側は全コライダを集めてリンク別の多重集合で双方向に照合する
// （余分なコライダや、collision を持たないリンクへの付着も検出するため）。
// URDF に box でない collision が現れたら、このテストは失敗として知らせる
// （干渉検査ツールが入力エラーにするのと同じ対象範囲）。
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;

namespace Robots.Quadruped.Tests
{
    public class QuadrupedGeometryTests
    {
        const string PrefabPath = "Assets/Robots/Quadruped/Prefabs/quadruped.prefab";
        const float Tol = 0.0001f;

        GameObject instance;

        [SetUp]
        public void SetUp()
        {
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
            Assert.IsNotNull(prefab, $"プレハブがありません: {PrefabPath}（QuadrupedModelBuilder で生成してください）");
            instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
            Assert.IsNotNull(instance);
        }

        [TearDown]
        public void TearDown()
        {
            if (instance != null) Object.DestroyImmediate(instance);
        }

        static Vector3 ParseVec3(string s)
        {
            var p = s.Split(' ');
            return new Vector3(
                float.Parse(p[0], CultureInfo.InvariantCulture),
                float.Parse(p[1], CultureInfo.InvariantCulture),
                float.Parse(p[2], CultureInfo.InvariantCulture));
        }

        static List<Vector3> Sorted(List<Vector3> v)
        {
            return v.OrderBy(e => e.x).ThenBy(e => e.y).ThenBy(e => e.z).ToList();
        }

        [Test]
        public void PrefabCollisionSizesMatchUrdf()
        {
            // URDF はビルダーと同じ相対位置から読む（unity/ の 2 つ上がリポジトリ直下）。
            string urdfPath = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..",
                "ros2_ws", "src", "quadruped_description", "urdf", "quadruped.urdf"));
            Assert.IsTrue(File.Exists(urdfPath), $"URDF がありません: {urdfPath}");
            var doc = XDocument.Load(urdfPath);

            var expected = new Dictionary<string, List<Vector3>>();
            int expectedTotal = 0;
            foreach (var linkEl in doc.Root.Elements("link"))
            {
                var sizes = new List<Vector3>();
                foreach (var colEl in linkEl.Elements("collision"))
                {
                    var box = colEl.Element("geometry")?.Element("box");
                    Assert.IsNotNull(box,
                        $"{(string)linkEl.Attribute("name")} に box でない collision があります" +
                        "（干渉検査ツールの対象外のため、ここで失敗として知らせる）");
                    var s = ParseVec3((string)box.Attribute("size"));
                    sizes.Add(new Vector3(s.y, s.z, s.x)); // ConvertSize と同じ (y, z, x)
                }
                if (sizes.Count > 0)
                    expected[(string)linkEl.Attribute("name")] = sizes;
                expectedTotal += sizes.Count;
            }
            Assert.IsNotEmpty(expected, "URDF に collision の box がありません");
            Assert.AreEqual(9, expectedTotal, "URDF の collision 箱の総数（デッキ 1 + 脚 8）");

            // プレハブ側は全コライダを集め、親リンク名で分けて照合する。
            // 衝突形状はリンクの直接の子（名前 collision / collision_N）に付く。
            var colliders = instance.GetComponentsInChildren<Collider>(true);
            Assert.AreEqual(expectedTotal, colliders.Length, "プレハブのコライダ総数");
            var actual = new Dictionary<string, List<Vector3>>();
            foreach (var col in colliders)
            {
                var bc = col as BoxCollider;
                Assert.IsNotNull(bc, $"{col.gameObject.name} に BoxCollider でないコライダがあります");
                string linkName = col.transform.parent != null ? col.transform.parent.name : "";
                if (!actual.TryGetValue(linkName, out var list))
                    actual[linkName] = list = new List<Vector3>();
                list.Add(bc.size);
            }
            Assert.AreEqual(expected.Count, actual.Count, "collision を持つリンクの数");
            foreach (var kv in expected)
            {
                Assert.IsTrue(actual.TryGetValue(kv.Key, out var act),
                    $"{kv.Key} のコライダがプレハブにありません");
                var exp = Sorted(kv.Value);
                var actSorted = Sorted(act);
                Assert.AreEqual(exp.Count, actSorted.Count, $"{kv.Key} の BoxCollider の数");
                for (int i = 0; i < exp.Count; i++)
                {
                    Assert.AreEqual(exp[i].x, actSorted[i].x, Tol, $"{kv.Key}[{i}].x");
                    Assert.AreEqual(exp[i].y, actSorted[i].y, Tol, $"{kv.Key}[{i}].y");
                    Assert.AreEqual(exp[i].z, actSorted[i].z, Tol, $"{kv.Key}[{i}].z");
                }
            }
        }
    }
}
