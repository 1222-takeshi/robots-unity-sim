using System;
using NUnit.Framework;
using UnityEngine;
using Object = UnityEngine.Object;

namespace Robots.WheelDuck.Tests
{
    public class WheelDuckPropsBuilderTests
    {
        const float Tol = 0.0005f;
        static readonly Vector3 VehiclePosition = new Vector3(0f, 0.03f, 0f);
        const float DeckTopY = 0.0536f;

        [Test]
        public void Build_CreatesTrayZonesAndPickObjects()
        {
            var root = WheelDuckPropsBuilder.Build(VehiclePosition, DeckTopY);
            try
            {
                Assert.IsNotNull(root.transform.Find(WheelDuckLayout.TrayName));
                Assert.IsNotNull(root.transform.Find("PickZoneMat"));
                Assert.IsNotNull(root.transform.Find("PlaceZoneMat"));
                foreach (var def in WheelDuckLayout.PickObjects)
                    Assert.IsNotNull(root.transform.Find(def.Name), def.Name);
                var tray = root.transform.Find(WheelDuckLayout.TrayName);
                Assert.IsNotNull(tray.Find("TrayFloor"));
                Assert.IsNotNull(tray.Find("TrayWallL"));
                Assert.IsNotNull(tray.Find("TrayWallR"));
                Assert.IsNotNull(tray.Find("TrayWallF"));
            }
            finally
            {
                Object.DestroyImmediate(root);
            }
        }

        [Test]
        public void PickObjects_RestOnFloorAtLayoutPositions()
        {
            var root = WheelDuckPropsBuilder.Build(VehiclePosition, DeckTopY);
            try
            {
                foreach (var def in WheelDuckLayout.PickObjects)
                {
                    var go = root.transform.Find(def.Name).gameObject;
                    Assert.AreEqual(def.Scale.x, go.transform.localScale.x, Tol, def.Name);
                    Assert.AreEqual(def.Scale.y, go.transform.localScale.y, Tol, def.Name);
                    Assert.AreEqual(def.Scale.z, go.transform.localScale.z, Tol, def.Name);
                    // 床（y=0）に接する：中心の高さ = 実高さの半分
                    float height = def.Shape == PrimitiveType.Cylinder
                        ? def.Scale.y * 2f
                        : def.Scale.y;
                    Assert.AreEqual(height * 0.5f, go.transform.position.y, Tol, def.Name);
                    Assert.AreEqual(VehiclePosition.x + def.Offset.x, go.transform.position.x, Tol, def.Name);
                    Assert.AreEqual(VehiclePosition.z + def.Offset.z, go.transform.position.z, Tol, def.Name);
                    var body = go.GetComponent<Rigidbody>();
                    Assert.IsNotNull(body, def.Name);
                    Assert.AreEqual(WheelDuckLayout.PickObjectMass, body.mass, Tol, def.Name);
                    Assert.IsNotNull(go.GetComponent<Collider>(), def.Name);
                }
            }
            finally
            {
                Object.DestroyImmediate(root);
            }
        }

        [Test]
        public void Cylinder_IsPhi32By64mm()
        {
            var cyl = Array.Find(WheelDuckLayout.PickObjects, d => d.Shape == PrimitiveType.Cylinder);
            Assert.AreEqual(0.032f, cyl.Scale.x, Tol);
            Assert.AreEqual(0.032f, cyl.Scale.z, Tol);
            // Unity の Cylinder プリミティブは高さ 2 単位のため、実高さは scale.y の2倍。
            Assert.AreEqual(0.064f, cyl.Scale.y * 2f, Tol);
        }

        [Test]
        public void Tray_SitsOnDeckFront()
        {
            var root = WheelDuckPropsBuilder.Build(VehiclePosition, DeckTopY);
            try
            {
                var tray = root.transform.Find(WheelDuckLayout.TrayName);
                Assert.AreEqual(DeckTopY, tray.position.y, Tol);
                Assert.AreEqual(VehiclePosition.x, tray.position.x, Tol);
                Assert.AreEqual(
                    VehiclePosition.z + WheelDuckLayout.TrayDeckOffsetZ, tray.position.z, Tol);
                var floor = tray.Find("TrayFloor");
                Assert.AreEqual(WheelDuckLayout.TrayFloorSize.x, floor.localScale.x, Tol);
                Assert.AreEqual(WheelDuckLayout.TrayFloorSize.y, floor.localScale.y, Tol);
                Assert.AreEqual(WheelDuckLayout.TrayFloorSize.z, floor.localScale.z, Tol);
            }
            finally
            {
                Object.DestroyImmediate(root);
            }
        }
    }
}
