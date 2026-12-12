// 追加シナリオの定義と生成結果が、正本（diff-drive-robot の
// tools/sim_eval/scenarios/obstacles.yaml と house.yaml、
// 設計・事前登録は docs/sim-cam-extra-scenarios.md）と一致することを
// 固定するテスト。正本を変えるときは両側を同時に変えること。
// 動的項目の設計は docs/psim-lsim-dynamic-scenarios-design.md。
// dynamic_probe の正本は tools/sim_eval/scenarios/dynamic_probe.yaml。
// dynamic_crossing_probe の正本は同 dynamic_crossing_probe.yaml。
// dynamic_clear の正本は同 dynamic_clear.yaml（正式計測）。
using NUnit.Framework;
using Robots.DiffDrive.Room;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveScenarioTests
    {
        const float Tol = 0.0005f;

        // 正本 obstacles.yaml の objects（name, kind, center x, center y,
        // size x, size y, height）。
        static readonly (string name, string kind, float cx, float cy, float sx, float sy, float h)[]
            ExpectedObstacles =
            {
                ("A1", "box", 0.55f, -0.55f, 0.40f, 0.40f, 0.40f),
                ("A2", "box", -0.55f, 0.55f, 0.40f, 0.40f, 0.40f),
                ("A3", "box", 1.60f, 0.10f, 0.30f, 0.30f, 0.40f),
                ("A4", "box", -1.60f, -0.15f, 0.30f, 0.30f, 0.40f),
                ("A5", "box", 0.10f, 1.60f, 0.30f, 0.30f, 0.40f),
            };

        // 正本 house.yaml の objects。ドア開口 D1 は P1a と P1b の間
        // （x 0.20〜1.10）、D2 は P3 の東端と P2 の西面の間
        // （x -1.25〜-0.65）。
        static readonly (string name, string kind, float cx, float cy, float sx, float sy, float h)[]
            ExpectedHouse =
            {
                ("P1a", "partition", -0.90f, 0.50f, 2.20f, 0.10f, 1.0f),
                ("P1b", "partition", 1.55f, 0.50f, 0.90f, 0.10f, 1.0f),
                ("P2", "partition", -0.60f, -1.55f, 0.10f, 0.90f, 1.0f),
                ("P3", "partition", -1.625f, -1.10f, 0.75f, 0.10f, 1.0f),
            };

        [Test]
        public void ObstaclesDefinition_MatchesCanonicalYaml()
        {
            AssertDefinition(DiffDriveScenarioKind.Obstacles, ExpectedObstacles);
        }

        [Test]
        public void HouseDefinition_MatchesCanonicalYaml()
        {
            AssertDefinition(DiffDriveScenarioKind.House, ExpectedHouse);
        }

        static void AssertDefinition(
            DiffDriveScenarioKind kind,
            (string name, string kind, float cx, float cy, float sx, float sy, float h)[] expected)
        {
            var defs = DiffDriveScenario.ObjectsFor(kind);
            Assert.AreEqual(expected.Length, defs.Count, "物体の数が正本と一致しません");
            for (int i = 0; i < expected.Length; i++)
            {
                var e = expected[i];
                var d = defs[i];
                Assert.AreEqual(e.name, d.name, $"{i} 番目の名前");
                Assert.AreEqual(e.kind, d.kind, $"{e.name} の kind");
                Assert.AreEqual(e.cx, d.center.x, Tol, $"{e.name} の中心 x");
                Assert.AreEqual(e.cy, d.center.y, Tol, $"{e.name} の中心 y");
                Assert.AreEqual(e.sx, d.size.x, Tol, $"{e.name} のサイズ x");
                Assert.AreEqual(e.sy, d.size.y, Tol, $"{e.name} のサイズ y");
                Assert.AreEqual(e.h, d.height, Tol, $"{e.name} の高さ");
            }
        }

        static readonly (string name, string kind, float cx, float cy, float sx, float sy, float h)[]
            ExpectedDynamicObjects = { ("B1", "box", 1.20f, -1.20f, 0.30f, 0.30f, 0.40f) };

        [Test]
        public void DynamicDefinition_MatchesCanonicalYaml()
        {
            const DiffDriveScenarioKind kind = DiffDriveScenarioKind.Dynamic;
            AssertDefinition(kind, ExpectedDynamicObjects);
            Assert.IsTrue(DiffDriveScenario.ObjectsFor(kind)[0].initiallyHidden);

            var actors = DiffDriveScenario.ActorsFor(kind);
            Assert.AreEqual(1, actors.Count);
            var actor = actors[0];
            Assert.AreEqual("M1", actor.name);
            Assert.AreEqual("box", actor.kind);
            Assert.AreEqual(new Vector2(0.30f, 0.30f), actor.size);
            Assert.AreEqual(0.40f, actor.height, Tol);
            Assert.AreEqual(2, actor.waypoints.Length);
            Assert.AreEqual(new Vector2(-1.50f, 0.80f), actor.waypoints[0].at);
            Assert.AreEqual(new Vector2(1.50f, 0.80f), actor.waypoints[1].at);
            Assert.AreEqual(0f, actor.waypoints[0].dwell, Tol);
            Assert.AreEqual(2f, actor.waypoints[1].dwell, Tol);
            Assert.IsFalse(actor.waypoints[0].hasSpeed);
            Assert.IsFalse(actor.waypoints[1].hasSpeed);
            Assert.AreEqual(0.25f, actor.speed, Tol);
            Assert.AreEqual(DiffDriveScenarioActorMode.Pingpong, actor.mode);
            Assert.AreEqual(DiffDriveScenarioActorStartKind.AtStart, actor.start.kind);
            Assert.IsFalse(actor.hasInitialYaw);
            Assert.IsTrue(actor.faceMotion);

            var events = DiffDriveScenario.EventsFor(kind);
            Assert.AreEqual(1, events.Count);
            var scenarioEvent = events[0];
            Assert.AreEqual("E1", scenarioEvent.name);
            Assert.AreEqual(DiffDriveScenarioTriggerKind.Time, scenarioEvent.trigger.kind);
            Assert.AreEqual(120f, scenarioEvent.trigger.at, Tol);
            Assert.IsFalse(scenarioEvent.hasRepeatEvery);
            Assert.AreEqual(1, scenarioEvent.actions.Length);
            Assert.AreEqual(DiffDriveScenarioActionKind.Show, scenarioEvent.actions[0].kind);
            Assert.AreEqual("B1", scenarioEvent.actions[0].target);
            Assert.IsEmpty(DiffDriveScenario.DoorwaysFor(kind));
        }

        static readonly (string name, string kind, float cx, float cy, float sx, float sy, float h)[]
            ExpectedDynamicProbeObjects = { ("B1", "box", -0.55f, -0.55f, 0.20f, 0.20f, 0.40f) };

        [Test]
        public void DynamicProbeDefinition_MatchesCanonicalYaml()
        {
            const DiffDriveScenarioKind kind = DiffDriveScenarioKind.DynamicProbe;
            AssertDefinition(kind, ExpectedDynamicProbeObjects);
            Assert.IsFalse(DiffDriveScenario.ObjectsFor(kind)[0].initiallyHidden,
                "B1 は開始時から表示し、E_REPEAT の冪等な show の対象にする");

            var actors = DiffDriveScenario.ActorsFor(kind);
            Assert.AreEqual(3, actors.Count);

            var t1 = actors[0];
            AssertProbeActor(t1, "T1", new Vector2(0.20f, 0.20f), 0.40f, 0.20f,
                DiffDriveScenarioActorMode.Once, DiffDriveScenarioActorStartKind.Triggered);
            Assert.AreEqual(3, t1.waypoints.Length);
            AssertWaypoint(t1.waypoints[0], 0.55f, -0.55f);
            AssertWaypoint(t1.waypoints[1], 0.55f, 0.0f, hasSpeed: true, speed: 0.10f, dwell: 3.0f);
            AssertWaypoint(t1.waypoints[2], 0.55f, 0.55f);
            Assert.IsTrue(t1.hasInitialYaw);
            Assert.AreEqual(0.7f, t1.initialYaw, Tol);
            Assert.IsFalse(t1.faceMotion);
            AssertProbeEgoWithin(t1.start.trigger, 1.2f, 0.0f);

            var h1 = actors[1];
            AssertProbeActor(h1, "H1", new Vector2(0.20f, 0.20f), 0.40f, 0.20f,
                DiffDriveScenarioActorMode.Loop, DiffDriveScenarioActorStartKind.Hidden);
            Assert.AreEqual(4, h1.waypoints.Length);
            AssertWaypoint(h1.waypoints[0], -0.65f, 0.65f);
            AssertWaypoint(h1.waypoints[1], -0.25f, 0.65f);
            AssertWaypoint(h1.waypoints[2], -0.25f, 0.25f);
            AssertWaypoint(h1.waypoints[3], -0.65f, 0.25f);
            Assert.IsFalse(h1.hasInitialYaw);
            Assert.IsTrue(h1.faceMotion);

            var dp1 = actors[2];
            AssertProbeActor(dp1, "DP1", new Vector2(0.40f, 0.06f), 1.0f, 0.15f,
                DiffDriveScenarioActorMode.Once, DiffDriveScenarioActorStartKind.AtStart);
            Assert.AreEqual(2, dp1.waypoints.Length);
            AssertWaypoint(dp1.waypoints[0], 0.0f, -0.65f);
            AssertWaypoint(dp1.waypoints[1], 0.45f, -0.65f);
            Assert.IsFalse(dp1.hasInitialYaw);
            Assert.IsTrue(dp1.faceMotion);

            var doorways = DiffDriveScenario.DoorwaysFor(kind);
            Assert.AreEqual(1, doorways.Count);
            Assert.AreEqual("D1", doorways[0].name);
            Assert.AreEqual(new Vector4(-0.20f, -0.68f, 0.20f, -0.62f), doorways[0].rect);
            Assert.AreEqual("DP1", doorways[0].panel);

            var events = DiffDriveScenario.EventsFor(kind);
            Assert.AreEqual(5, events.Count);
            // ego_within の 4 件（名前、円の中心、action、対象、ドア開口、open）。
            // 1 イベント 1 action で、半径はすべて 0.25 m。
            var expected = new (string name, float cx, float cy,
                DiffDriveScenarioActionKind action, string target, string doorway, bool open)[]
            {
                ("E_SHOW_H1", 1.2f, 1.2f, DiffDriveScenarioActionKind.Show, "H1", null, false),
                ("E_OPEN_D1", -1.2f, 1.2f, DiffDriveScenarioActionKind.SetDoor, null, "D1", true),
                ("E_HIDE_H1", -1.2f, -1.2f, DiffDriveScenarioActionKind.Hide, "H1", null, false),
                ("E_CLOSE_D1", 1.2f, -1.2f, DiffDriveScenarioActionKind.SetDoor, null, "D1", false),
            };
            for (int i = 0; i < expected.Length; i++)
            {
                var e = expected[i];
                var scenarioEvent = events[i];
                Assert.AreEqual(e.name, scenarioEvent.name, $"{i} 番目のイベント名");
                AssertProbeEgoWithin(scenarioEvent.trigger, e.cx, e.cy);
                Assert.IsFalse(scenarioEvent.hasRepeatEvery, $"{e.name} は繰り返さない");
                Assert.AreEqual(1, scenarioEvent.actions.Length, $"{e.name} は 1 action");
                Assert.AreEqual(e.action, scenarioEvent.actions[0].kind, $"{e.name} の action");
                Assert.AreEqual(e.target, scenarioEvent.actions[0].target, $"{e.name} の対象");
                Assert.AreEqual(e.doorway, scenarioEvent.actions[0].doorway, $"{e.name} のドア開口");
                Assert.AreEqual(e.open, scenarioEvent.actions[0].open, $"{e.name} の open");
            }

            var repeat = events[4];
            Assert.AreEqual("E_REPEAT", repeat.name);
            Assert.AreEqual(DiffDriveScenarioTriggerKind.Time, repeat.trigger.kind);
            Assert.AreEqual(120.0f, repeat.trigger.at, Tol);
            Assert.IsTrue(repeat.hasRepeatEvery);
            Assert.AreEqual(30.0f, repeat.repeatEvery, Tol);
            Assert.AreEqual(1, repeat.actions.Length);
            Assert.AreEqual(DiffDriveScenarioActionKind.Show, repeat.actions[0].kind);
            Assert.AreEqual("B1", repeat.actions[0].target);
            Assert.DoesNotThrow(() => DiffDriveDynamicRuntime.EnsureSupportedEvents(events));
        }

        [Test]
        public void DynamicCrossingProbeDefinition_MatchesCanonicalYaml()
        {
            const DiffDriveScenarioKind kind = DiffDriveScenarioKind.DynamicCrossingProbe;
            var dimensions = DiffDriveRoomDimensions.BuilderDefaults;
            Assert.AreEqual(4.0f, dimensions.innerWidth, Tol);
            Assert.AreEqual(4.0f, dimensions.innerDepth, Tol);
            Assert.AreEqual(0.05f, dimensions.wallThickness, Tol);
            Assert.AreEqual(1.0f, dimensions.wallHeight, Tol);
            Assert.IsEmpty(DiffDriveScenario.ObjectsFor(kind));
            Assert.IsEmpty(DiffDriveScenario.DoorwaysFor(kind));

            var actors = DiffDriveScenario.ActorsFor(kind);
            Assert.AreEqual(1, actors.Count);
            var x1 = actors[0];
            AssertProbeActor(x1, "X1", new Vector2(0.20f, 0.20f), 0.40f, 0.15f,
                DiffDriveScenarioActorMode.Once, DiffDriveScenarioActorStartKind.Hidden);
            Assert.AreEqual(2, x1.waypoints.Length);
            AssertWaypoint(x1.waypoints[0], 0.45f, 1.15f);
            AssertWaypoint(x1.waypoints[1], 1.15f, 0.45f);
            Assert.IsFalse(x1.hasInitialYaw);
            Assert.AreEqual(0f, x1.initialYaw, Tol);
            Assert.IsTrue(x1.faceMotion);

            var events = DiffDriveScenario.EventsFor(kind);
            Assert.AreEqual(1, events.Count);
            var show = events[0];
            Assert.AreEqual("E_SHOW_X1", show.name);
            Assert.AreEqual(DiffDriveScenarioTriggerKind.EgoWithin, show.trigger.kind);
            Assert.AreEqual(new Vector2(0.35f, 0.35f), show.trigger.center);
            Assert.AreEqual(0.15f, show.trigger.radius, Tol);
            Assert.AreEqual(0f, show.trigger.at, Tol);
            Assert.IsFalse(show.hasRepeatEvery);
            Assert.AreEqual(0f, show.repeatEvery, Tol);
            Assert.AreEqual(1, show.actions.Length);
            Assert.AreEqual(DiffDriveScenarioActionKind.Show, show.actions[0].kind);
            Assert.AreEqual("X1", show.actions[0].target);
            Assert.IsNull(show.actions[0].doorway);
            Assert.IsFalse(show.actions[0].open);
            Assert.IsNull(show.actions[0].key);
            Assert.IsNull(show.actions[0].value);
            Assert.DoesNotThrow(() => DiffDriveDynamicRuntime.EnsureSupportedEvents(events));
        }

        [Test]
        public void DynamicClearDefinition_MatchesCanonicalYaml()
        {
            const DiffDriveScenarioKind kind = DiffDriveScenarioKind.DynamicClear;
            var dimensions = DiffDriveRoomDimensions.BuilderDefaults;
            Assert.AreEqual(4.0f, dimensions.innerWidth, Tol);
            Assert.AreEqual(4.0f, dimensions.innerDepth, Tol);
            Assert.AreEqual(0.05f, dimensions.wallThickness, Tol);
            Assert.AreEqual(1.0f, dimensions.wallHeight, Tol);
            Assert.IsEmpty(DiffDriveScenario.ObjectsFor(kind));
            Assert.IsEmpty(DiffDriveScenario.DoorwaysFor(kind));
            Assert.IsEmpty(DiffDriveScenario.EventsFor(kind));

            var actors = DiffDriveScenario.ActorsFor(kind);
            Assert.AreEqual(1, actors.Count);
            var a1 = actors[0];
            AssertProbeActor(a1, "A1", new Vector2(0.20f, 0.20f), 0.40f, 0.15f,
                DiffDriveScenarioActorMode.Pingpong, DiffDriveScenarioActorStartKind.AtStart);
            Assert.AreEqual(2, a1.waypoints.Length);
            AssertWaypoint(a1.waypoints[0], -0.50f, 1.75f);
            AssertWaypoint(a1.waypoints[1], 0.50f, 1.75f);
            Assert.IsFalse(a1.hasInitialYaw);
            Assert.AreEqual(0f, a1.initialYaw, Tol);
            Assert.IsTrue(a1.faceMotion);
            Assert.AreEqual(DiffDriveScenarioTriggerKind.Time, a1.start.trigger.kind);
            Assert.AreEqual(0f, a1.start.trigger.at, Tol);
            Assert.AreEqual(Vector2.zero, a1.start.trigger.center);
            Assert.AreEqual(0f, a1.start.trigger.radius, Tol);
        }

        static void AssertProbeActor(
            DiffDriveScenarioActor actor, string name, Vector2 size, float height, float speed,
            DiffDriveScenarioActorMode mode, DiffDriveScenarioActorStartKind start)
        {
            Assert.AreEqual(name, actor.name);
            Assert.AreEqual("box", actor.kind, $"{name} の kind");
            Assert.AreEqual(size, actor.size, $"{name} のサイズ");
            Assert.AreEqual(height, actor.height, Tol, $"{name} の高さ");
            Assert.AreEqual(speed, actor.speed, Tol, $"{name} の速度");
            Assert.AreEqual(mode, actor.mode, $"{name} の mode");
            Assert.AreEqual(start, actor.start.kind, $"{name} の start");
        }

        static void AssertWaypoint(
            DiffDriveScenarioWaypoint waypoint, float x, float y,
            bool hasSpeed = false, float speed = 0f, float dwell = 0f)
        {
            Assert.AreEqual(new Vector2(x, y), waypoint.at);
            Assert.AreEqual(hasSpeed, waypoint.hasSpeed, $"({x}, {y}) の速度上書きの有無");
            Assert.AreEqual(speed, waypoint.speed, Tol, $"({x}, {y}) の区間速度");
            Assert.AreEqual(dwell, waypoint.dwell, Tol, $"({x}, {y}) の dwell");
        }

        // dynamic_probe の ego_within は半径 0.25 m で共通。
        static void AssertProbeEgoWithin(DiffDriveScenarioTrigger trigger, float x, float y)
        {
            Assert.AreEqual(DiffDriveScenarioTriggerKind.EgoWithin, trigger.kind);
            Assert.AreEqual(new Vector2(x, y), trigger.center);
            Assert.AreEqual(0.25f, trigger.radius, Tol);
        }

        [TestCase(DiffDriveScenarioKind.Plain)]
        [TestCase(DiffDriveScenarioKind.Obstacles)]
        [TestCase(DiffDriveScenarioKind.House)]
        public void ExistingScenarios_HaveNoDynamicDefinitions(DiffDriveScenarioKind kind)
        {
            Assert.IsEmpty(DiffDriveScenario.ActorsFor(kind));
            Assert.IsEmpty(DiffDriveScenario.EventsFor(kind));
            Assert.IsEmpty(DiffDriveScenario.DoorwaysFor(kind));
            foreach (var obj in DiffDriveScenario.ObjectsFor(kind))
                Assert.IsFalse(obj.initiallyHidden);
        }

        [Test]
        public void DynamicRuntime_SetEnvironment_IsUnsupported()
        {
            var events = new[]
            {
                new DiffDriveScenarioEvent
                {
                    name = "E1",
                    actions = new[]
                    {
                        new DiffDriveScenarioAction
                        {
                            kind = DiffDriveScenarioActionKind.SetEnvironment,
                            key = "lighting",
                            value = "1",
                        },
                    },
                },
            };

            var exception = Assert.Throws<System.NotSupportedException>(
                () => DiffDriveDynamicRuntime.EnsureSupportedEvents(events));
            StringAssert.Contains("set_environment is unsupported", exception.Message);
            Assert.DoesNotThrow(() => DiffDriveDynamicRuntime.EnsureSupportedEvents(
                DiffDriveScenario.EventsFor(DiffDriveScenarioKind.Dynamic)));
        }

        [Test]
        public void Plain_HasNoObjects()
        {
            Assert.AreEqual(0, DiffDriveScenario.ObjectsFor(DiffDriveScenarioKind.Plain).Count);
        }

        [Test]
        public void NameAndTryParse_RoundTrip()
        {
            Assert.AreEqual("plain", DiffDriveScenario.Name(DiffDriveScenarioKind.Plain));
            Assert.AreEqual("obstacles", DiffDriveScenario.Name(DiffDriveScenarioKind.Obstacles));
            Assert.AreEqual("house", DiffDriveScenario.Name(DiffDriveScenarioKind.House));
            Assert.IsTrue(DiffDriveScenario.TryParse("plain", out var plain));
            Assert.AreEqual(DiffDriveScenarioKind.Plain, plain);
            Assert.IsTrue(DiffDriveScenario.TryParse("Obstacles", out var obstacles));
            Assert.AreEqual(DiffDriveScenarioKind.Obstacles, obstacles);
            Assert.IsTrue(DiffDriveScenario.TryParse(" house ", out var house));
            Assert.AreEqual(DiffDriveScenarioKind.House, house);
            Assert.AreEqual("dynamic", DiffDriveScenario.Name(DiffDriveScenarioKind.Dynamic));
            Assert.IsTrue(DiffDriveScenario.TryParse("dynamic", out var dynamicKind));
            Assert.AreEqual(DiffDriveScenarioKind.Dynamic, dynamicKind);
            Assert.AreEqual("dynamic_probe", DiffDriveScenario.Name(DiffDriveScenarioKind.DynamicProbe));
            Assert.IsTrue(DiffDriveScenario.TryParse("dynamic_probe", out var probeKind));
            Assert.AreEqual(DiffDriveScenarioKind.DynamicProbe, probeKind);
            Assert.IsTrue(DiffDriveScenario.TryParse(" Dynamic_Probe ", out var probeMixedCase));
            Assert.AreEqual(DiffDriveScenarioKind.DynamicProbe, probeMixedCase);
            Assert.AreEqual("dynamic_crossing_probe", DiffDriveScenario.Name(DiffDriveScenarioKind.DynamicCrossingProbe));
            Assert.IsTrue(DiffDriveScenario.TryParse("dynamic_crossing_probe", out var crossingKind));
            Assert.AreEqual(DiffDriveScenarioKind.DynamicCrossingProbe, crossingKind);
            Assert.IsTrue(DiffDriveScenario.TryParse(" Dynamic_Crossing_Probe ", out var crossingMixedCase));
            Assert.AreEqual(DiffDriveScenarioKind.DynamicCrossingProbe, crossingMixedCase);
            Assert.AreEqual("dynamic_clear", DiffDriveScenario.Name(DiffDriveScenarioKind.DynamicClear));
            Assert.IsTrue(DiffDriveScenario.TryParse("dynamic_clear", out var clearKind));
            Assert.AreEqual(DiffDriveScenarioKind.DynamicClear, clearKind);
            Assert.IsTrue(DiffDriveScenario.TryParse(" Dynamic_Clear ", out var clearMixedCase));
            Assert.AreEqual(DiffDriveScenarioKind.DynamicClear, clearMixedCase);
            Assert.IsFalse(DiffDriveScenario.TryParse("unknown", out _));
            Assert.IsFalse(DiffDriveScenario.TryParse("", out _));
            Assert.IsFalse(DiffDriveScenario.TryParse(null, out _));
        }

        [Test]
        public void Builder_Plain_CreatesNoScenarioObjects()
        {
            var room = DiffDriveRoomBuilder.Build(DiffDriveRoomDimensions.BuilderDefaults);
            try
            {
                Assert.AreEqual(DiffDriveScenarioKind.Plain, room.scenario);
                Assert.IsNull(room.scenarioObjects);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void Builder_Obstacles_CreatesRegisteredObjects()
        {
            var room = DiffDriveRoomBuilder.Build(
                DiffDriveRoomDimensions.BuilderDefaults, DiffDriveScenarioKind.Obstacles);
            try
            {
                Assert.AreEqual(DiffDriveScenarioKind.Obstacles, room.scenario);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                AssertBuiltObjects(room, ExpectedObstacles);
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void Builder_House_CreatesRegisteredObjects()
        {
            var room = DiffDriveRoomBuilder.Build(
                DiffDriveRoomDimensions.BuilderDefaults, DiffDriveScenarioKind.House);
            try
            {
                Assert.AreEqual(DiffDriveScenarioKind.House, room.scenario);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                AssertBuiltObjects(room, ExpectedHouse);
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void Builder_Dynamic_PlacesActorsAndHiddenObjects()
        {
            var room = DiffDriveRoomBuilder.Build(
                DiffDriveRoomDimensions.BuilderDefaults, DiffDriveScenarioKind.Dynamic);
            try
            {
                Assert.AreEqual(DiffDriveScenarioKind.Dynamic, room.scenario);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                AssertBuiltObjects(room, ExpectedDynamicObjects);
                Assert.IsFalse(room.scenarioObjects.Find("B1").gameObject.activeSelf);

                Assert.IsNotNull(room.scenarioActors);
                Assert.AreEqual(DiffDriveRoomBuilder.ScenarioActorsName, room.scenarioActors.name);
                Assert.AreEqual(room.transform, room.scenarioActors.parent);
                Assert.AreEqual(1, room.scenarioActors.childCount);
                var actor = room.scenarioActors.Find("M1");
                Assert.IsNotNull(actor);
                Assert.IsTrue(actor.gameObject.activeSelf);
                Assert.AreEqual(-1.50f, MapCenterX(actor), Tol);
                Assert.AreEqual(0.80f, MapCenterY(actor), Tol);
                Assert.IsNotNull(actor.GetComponent<Collider>());
                Assert.IsNotNull(room.GetComponent<DiffDriveDynamicRuntime>());
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void Builder_DynamicProbe_PlacesActorsHiddenAndDoorPanel()
        {
            var room = DiffDriveRoomBuilder.Build(
                DiffDriveRoomDimensions.BuilderDefaults, DiffDriveScenarioKind.DynamicProbe);
            try
            {
                Assert.AreEqual(DiffDriveScenarioKind.DynamicProbe, room.scenario);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                AssertBuiltObjects(room, ExpectedDynamicProbeObjects);
                Assert.IsTrue(room.scenarioObjects.Find("B1").gameObject.activeSelf,
                    "B1 は開始時から表示する");

                Assert.IsNotNull(room.scenarioActors);
                Assert.AreEqual(DiffDriveRoomBuilder.ScenarioActorsName, room.scenarioActors.name);
                Assert.AreEqual(room.transform, room.scenarioActors.parent);
                Assert.AreEqual(3, room.scenarioActors.childCount);

                // triggered の T1 は発火前も初期位置に表示される。
                var t1 = room.scenarioActors.Find("T1");
                Assert.IsNotNull(t1);
                Assert.IsTrue(t1.gameObject.activeSelf);
                Assert.AreEqual(0.55f, MapCenterX(t1), Tol);
                Assert.AreEqual(-0.55f, MapCenterY(t1), Tol);
                Assert.IsNotNull(t1.GetComponent<Collider>());

                // hidden の H1 は show まで非表示で、初期位置に置かれる。
                var h1 = room.scenarioActors.Find("H1");
                Assert.IsNotNull(h1);
                Assert.IsFalse(h1.gameObject.activeSelf);
                Assert.AreEqual(-0.65f, MapCenterX(h1), Tol);
                Assert.AreEqual(0.65f, MapCenterY(h1), Tol);
                Assert.IsNotNull(h1.GetComponent<Collider>());

                // パネル DP1 は閉位置でドア開口 D1 の rect をちょうど塞ぐ。
                var dp1 = room.scenarioActors.Find("DP1");
                Assert.IsNotNull(dp1);
                Assert.IsTrue(dp1.gameObject.activeSelf);
                Assert.AreEqual(0.0f, MapCenterX(dp1), Tol);
                Assert.AreEqual(-0.65f, MapCenterY(dp1), Tol);
                Assert.AreEqual(0.5f, dp1.localPosition.y, Tol);
                Assert.AreEqual(0.40f, MapSizeX(dp1), Tol);
                Assert.AreEqual(0.06f, MapSizeY(dp1), Tol);
                Assert.AreEqual(1.0f, dp1.localScale.y, Tol);
                Assert.AreEqual(-0.20f, MapCenterX(dp1) - MapSizeX(dp1) * 0.5f, Tol);
                Assert.AreEqual(0.20f, MapCenterX(dp1) + MapSizeX(dp1) * 0.5f, Tol);
                Assert.AreEqual(-0.68f, MapCenterY(dp1) - MapSizeY(dp1) * 0.5f, Tol);
                Assert.AreEqual(-0.62f, MapCenterY(dp1) + MapSizeY(dp1) * 0.5f, Tol);
                Assert.IsNotNull(dp1.GetComponent<Collider>());

                Assert.IsNotNull(room.GetComponent<DiffDriveDynamicRuntime>());
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void Builder_DynamicCrossingProbe_PlacesHiddenActorOnly()
        {
            var room = DiffDriveRoomBuilder.Build(
                DiffDriveRoomDimensions.BuilderDefaults, DiffDriveScenarioKind.DynamicCrossingProbe);
            try
            {
                Assert.AreEqual(DiffDriveScenarioKind.DynamicCrossingProbe, room.scenario);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                Assert.IsNull(room.scenarioObjects, "objects は無い");

                Assert.IsNotNull(room.scenarioActors);
                Assert.AreEqual(DiffDriveRoomBuilder.ScenarioActorsName, room.scenarioActors.name);
                Assert.AreEqual(room.transform, room.scenarioActors.parent);
                Assert.AreEqual(1, room.scenarioActors.childCount);

                // hidden の X1 は show まで非表示で、初期位置に置かれる。
                var x1 = room.scenarioActors.Find("X1");
                Assert.IsNotNull(x1);
                Assert.IsFalse(x1.gameObject.activeSelf);
                Assert.AreEqual(0.45f, MapCenterX(x1), Tol);
                Assert.AreEqual(1.15f, MapCenterY(x1), Tol);
                Assert.AreEqual(0.20f, x1.localPosition.y, Tol);
                Assert.AreEqual(0.20f, MapSizeX(x1), Tol);
                Assert.AreEqual(0.20f, MapSizeY(x1), Tol);
                Assert.AreEqual(0.40f, x1.localScale.y, Tol);
                Assert.IsNotNull(x1.GetComponent<Collider>());
                Assert.IsNotNull(room.GetComponent<DiffDriveDynamicRuntime>());
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        [Test]
        public void Builder_DynamicClear_PlacesVisibleActorOnly()
        {
            var room = DiffDriveRoomBuilder.Build(
                DiffDriveRoomDimensions.BuilderDefaults, DiffDriveScenarioKind.DynamicClear);
            try
            {
                Assert.AreEqual(DiffDriveScenarioKind.DynamicClear, room.scenario);
                Assert.IsTrue(DiffDriveRoomChecks.TryValidate(room, out string error), error);
                Assert.IsNull(room.scenarioObjects, "objects は無い");

                Assert.IsNotNull(room.scenarioActors);
                Assert.AreEqual(DiffDriveRoomBuilder.ScenarioActorsName, room.scenarioActors.name);
                Assert.AreEqual(room.transform, room.scenarioActors.parent);
                Assert.AreEqual(1, room.scenarioActors.childCount);

                // at_start の A1 は開始時から表示され、初期位置に置かれる
                // （Builder が非表示にするのは hidden アクターだけ）。
                var a1 = room.scenarioActors.Find("A1");
                Assert.IsNotNull(a1);
                Assert.IsTrue(a1.gameObject.activeSelf);
                Assert.AreEqual(-0.50f, MapCenterX(a1), Tol);
                Assert.AreEqual(1.75f, MapCenterY(a1), Tol);
                Assert.AreEqual(0.20f, a1.localPosition.y, Tol);
                Assert.AreEqual(0.20f, MapSizeX(a1), Tol);
                Assert.AreEqual(0.20f, MapSizeY(a1), Tol);
                Assert.AreEqual(0.40f, a1.localScale.y, Tol);
                Assert.IsNotNull(a1.GetComponent<Collider>());
                Assert.IsNotNull(room.GetComponent<DiffDriveDynamicRuntime>());
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }

        // 生成物の Unity 座標を map フレームへ戻す変換（配置変換
        // Unity = (-map y, ·, map x) の逆）。
        static float MapCenterX(Transform part) => part.localPosition.z;
        static float MapCenterY(Transform part) => -part.localPosition.x;
        static float MapSizeX(Transform part) => part.localScale.z;
        static float MapSizeY(Transform part) => part.localScale.x;

        static void AssertBuiltObjects(
            DiffDriveRoom room,
            (string name, string kind, float cx, float cy, float sx, float sy, float h)[] expected)
        {
            Assert.IsNotNull(room.scenarioObjects);
            Assert.AreEqual(DiffDriveRoomBuilder.ScenarioObjectsName, room.scenarioObjects.name);
            Assert.AreEqual(expected.Length, room.scenarioObjects.childCount);
            foreach (var e in expected)
            {
                var part = room.scenarioObjects.Find(e.name);
                Assert.IsNotNull(part, $"{e.name} が生成されていません");
                // 生成物の Unity 座標を、システム共通の変換
                // （Unity = (-map y, ·, map x)）で map フレームへ戻して
                // 正本の登録値と照合する。Unity 座標のまま照合すると、
                // 配置側と同じ誤った対応づけ同士で一致してしまい、
                // 回転した配置を検出できない（再発防止）。
                Assert.AreEqual(e.cx, MapCenterX(part), Tol, $"{e.name} の中心 x（map）");
                Assert.AreEqual(e.h * 0.5f, part.localPosition.y, Tol, $"{e.name} の y（中心高さ）");
                Assert.AreEqual(e.cy, MapCenterY(part), Tol, $"{e.name} の中心 y（map）");
                Assert.AreEqual(e.sx, MapSizeX(part), Tol, $"{e.name} のサイズ x（map）");
                Assert.AreEqual(e.h, part.localScale.y, Tol, $"{e.name} の高さ");
                Assert.AreEqual(e.sy, MapSizeY(part), Tol, $"{e.name} のサイズ y（map）");
                Assert.IsNotNull(part.GetComponent<Collider>(), $"{e.name} に Collider がありません");
            }
        }

        [Test]
        public void Builder_House_LeavesDoorwaysOpen()
        {
            var room = DiffDriveRoomBuilder.Build(
                DiffDriveRoomDimensions.BuilderDefaults, DiffDriveScenarioKind.House);
            try
            {
                // ドア開口の端は map フレームの x で固定する（生成物を
                // map 換算して照合し、配置の回転を検出できるようにする）。
                // D1：P1a の東端が x = 0.20、P1b の西端が x = 1.10
                var p1a = room.scenarioObjects.Find("P1a");
                var p1b = room.scenarioObjects.Find("P1b");
                Assert.AreEqual(0.20f, MapCenterX(p1a) + MapSizeX(p1a) * 0.5f, Tol);
                Assert.AreEqual(1.10f, MapCenterX(p1b) - MapSizeX(p1b) * 0.5f, Tol);
                // D2：P3 の東端が x = -1.25、P2 の西面が x = -0.65
                var p3 = room.scenarioObjects.Find("P3");
                var p2 = room.scenarioObjects.Find("P2");
                Assert.AreEqual(-1.25f, MapCenterX(p3) + MapSizeX(p3) * 0.5f, Tol);
                Assert.AreEqual(-0.65f, MapCenterX(p2) - MapSizeX(p2) * 0.5f, Tol);
            }
            finally
            {
                Object.DestroyImmediate(room.gameObject);
            }
        }
    }
}
