// Sim Cam 追加シナリオ（障害物環境・家地形）の定義。
// 正本は diff-drive-robot リポジトリの次の 2 ファイルで、設計と
// 判定基準の事前登録は diff-drive-robot の docs/sim-cam-extra-scenarios.md
// （2026-11-29 に結果を見る前に固定）：
//   tools/sim_eval/scenarios/obstacles.yaml
//   tools/sim_eval/scenarios/house.yaml
// 本ファイルは正本と同値の定義を持ち、EditMode テスト
// （DiffDriveScenarioTests）で個数・位置・寸法の一致を固定する
// （部屋寸法が C# と Python の両側で対になっているのと同じ流儀）。
// 動的項目は docs/psim-lsim-dynamic-scenarios-design.md に従う。
// dynamic の正本は tools/sim_eval/scenarios/dynamic.yaml。
// dynamic_probe は合否基準を持たない未実走要素の試験シナリオで、
// 正本は tools/sim_eval/scenarios/dynamic_probe.yaml
// （diff-drive-robot 側の事前登録に対応）。
// dynamic_crossing_probe は到達中の横断を基準なしで観測する試験シナリオで、
// 正本は tools/sim_eval/scenarios/dynamic_crossing_probe.yaml
// （diff-drive-robot 側の事前登録に対応）。
// dynamic_clear は経路を塞がない動く物体がある環境の正式計測シナリオで、
// 正本は tools/sim_eval/scenarios/dynamic_clear.yaml
// （diff-drive-robot 側の事前登録に対応）。基準の所在は
// diff-drive-robot 側の計測前登録。
// 座標はすべて map フレーム（部屋中心が原点、単位は m）。
// Unity への配置はシステム共通の座標変換（Unity = (-map y, ·, map x)）
// で行う（DiffDriveRoomBuilder。README の座標変換と同じ約束）。
// 部屋そのもの（内寸 4 m x 4 m、壁の厚さ 0.05 m、高さ 1.0 m）は
// 全シナリオ共通で、DiffDriveRoomDimensions.BuilderDefaults と
// 正本 YAML の room 節が一致している。
using System;
using System.Collections.Generic;
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    public enum DiffDriveScenarioKind
    {
        /// <summary>素の部屋（従来どおり、追加の物体なし）。</summary>
        Plain = 0,
        /// <summary>シナリオA：障害物の多い環境（正本 obstacles.yaml）。</summary>
        Obstacles = 1,
        /// <summary>シナリオB：家の地形（正本 house.yaml）。</summary>
        House = 2,
        /// <summary>動く障害物と時刻イベントの検証（正本 dynamic.yaml）。</summary>
        Dynamic = 3,
        /// <summary>未実走要素の試験（正本 dynamic_probe.yaml、合否基準なし）。</summary>
        DynamicProbe = 4,
        /// <summary>到達中の横断の試験（正本 dynamic_crossing_probe.yaml、合否基準なし）。</summary>
        DynamicCrossingProbe = 5,
        /// <summary>経路を塞がない動く物体の正式計測（正本 dynamic_clear.yaml）。</summary>
        DynamicClear = 6,
    }

    /// <summary>シナリオ内の直方体 1 個の定義（map フレーム）。</summary>
    [Serializable]
    public struct DiffDriveScenarioObject
    {
        [Tooltip("物体名（正本 YAML の name）")]
        public string name;
        [Tooltip("種別（正本 YAML の kind）：box = 障害物、partition = 間仕切り")]
        public string kind;
        [Tooltip("中心 [m]（map フレームの x, y）")]
        public Vector2 center;
        [Tooltip("フットプリント [m]（x 方向, y 方向）")]
        public Vector2 size;
        [Tooltip("高さ [m]")]
        public float height;
        [Tooltip("開始時に非表示にするか")]
        public bool initiallyHidden;
    }

    public enum DiffDriveScenarioTriggerKind
    {
        Time,
        EgoWithin,
    }

    public enum DiffDriveScenarioActorStartKind
    {
        AtStart,
        Triggered,
        Hidden,
    }

    public enum DiffDriveScenarioActorMode
    {
        Once,
        Loop,
        Pingpong,
    }

    public enum DiffDriveScenarioActionKind
    {
        Show,
        Hide,
        SetDoor,
        SetEnvironment,
    }

    [Serializable]
    public struct DiffDriveScenarioWaypoint
    {
        [Tooltip("到着点 [m]（map フレームの x, y）")]
        public Vector2 at;
        [Tooltip("到着区間の速度を上書きするか")]
        public bool hasSpeed;
        [Tooltip("到着区間の速度 [m/s]")]
        public float speed;
        [Tooltip("到着後の停止時間 [s]")]
        public float dwell;
    }

    [Serializable]
    public struct DiffDriveScenarioTrigger
    {
        [Tooltip("発火条件の種別")]
        public DiffDriveScenarioTriggerKind kind;
        [Tooltip("発火する sim 時刻 [s]")]
        public float at;
        [Tooltip("円の中心 [m]（map フレームの x, y）")]
        public Vector2 center;
        [Tooltip("円の半径 [m]")]
        public float radius;
    }

    [Serializable]
    public struct DiffDriveScenarioActorStart
    {
        [Tooltip("運動を開始する条件の種別")]
        public DiffDriveScenarioActorStartKind kind;
        [Tooltip("Triggered の開始条件")]
        public DiffDriveScenarioTrigger trigger;
    }

    [Serializable]
    public struct DiffDriveScenarioActor
    {
        [Tooltip("アクター名（物体名と重複不可）")]
        public string name;
        [Tooltip("形状の種別（box = 直方体）")]
        public string kind;
        [Tooltip("フットプリント [m]（x 方向, y 方向）")]
        public Vector2 size;
        [Tooltip("高さ [m]")]
        public float height;
        [Tooltip("経路の到着点の列（先頭は初期位置）")]
        public DiffDriveScenarioWaypoint[] waypoints;
        [Tooltip("区間の既定速度 [m/s]")]
        public float speed;
        [Tooltip("経路の繰り返し方")]
        public DiffDriveScenarioActorMode mode;
        [Tooltip("初期の向きを指定するか")]
        public bool hasInitialYaw;
        [Tooltip("初期の向き [rad]（map フレーム）")]
        public float initialYaw;
        [Tooltip("進行方向を向くか")]
        public bool faceMotion;
        [Tooltip("運動を開始する条件")]
        public DiffDriveScenarioActorStart start;
    }

    [Serializable]
    public struct DiffDriveScenarioAction
    {
        [Tooltip("操作の種別")]
        public DiffDriveScenarioActionKind kind;
        [Tooltip("表示・非表示の対象名")]
        public string target;
        [Tooltip("開閉するドア開口名")]
        public string doorway;
        [Tooltip("ドアを開くか")]
        public bool open;
        [Tooltip("環境条件の項目名（予約）")]
        public string key;
        [Tooltip("環境条件の値（予約）")]
        public string value;
    }

    [Serializable]
    public struct DiffDriveScenarioEvent
    {
        [Tooltip("イベント名")]
        public string name;
        [Tooltip("イベントの発火条件")]
        public DiffDriveScenarioTrigger trigger;
        [Tooltip("発火時に宣言順で適用する操作")]
        public DiffDriveScenarioAction[] actions;
        [Tooltip("時刻イベントを繰り返すか")]
        public bool hasRepeatEvery;
        [Tooltip("時刻イベントの繰り返し間隔 [s]")]
        public float repeatEvery;
    }

    [Serializable]
    public struct DiffDriveScenarioDoorway
    {
        [Tooltip("ドア開口名")]
        public string name;
        [Tooltip("開口の範囲 [m]（map フレームの x0, y0, x1, y1）")]
        public Vector4 rect;
        [Tooltip("パネルのアクター名（パネルなしの場合は空文字）")]
        public string panel;
    }

    public static class DiffDriveScenario
    {
        /// <summary>シナリオの識別名（正本 YAML の scenario と同じ文字列）。</summary>
        public static string Name(DiffDriveScenarioKind kind)
        {
            switch (kind)
            {
                case DiffDriveScenarioKind.Obstacles: return "obstacles";
                case DiffDriveScenarioKind.House: return "house";
                case DiffDriveScenarioKind.Dynamic: return "dynamic";
                case DiffDriveScenarioKind.DynamicProbe: return "dynamic_probe";
                case DiffDriveScenarioKind.DynamicCrossingProbe: return "dynamic_crossing_probe";
                case DiffDriveScenarioKind.DynamicClear: return "dynamic_clear";
                default: return "plain";
            }
        }

        /// <summary>識別名からシナリオを引く。大文字小文字は区別しない。</summary>
        public static bool TryParse(string value, out DiffDriveScenarioKind kind)
        {
            kind = DiffDriveScenarioKind.Plain;
            if (string.IsNullOrWhiteSpace(value)) return false;
            switch (value.Trim().ToLowerInvariant())
            {
                case "plain": kind = DiffDriveScenarioKind.Plain; return true;
                case "obstacles": kind = DiffDriveScenarioKind.Obstacles; return true;
                case "house": kind = DiffDriveScenarioKind.House; return true;
                case "dynamic": kind = DiffDriveScenarioKind.Dynamic; return true;
                case "dynamic_probe": kind = DiffDriveScenarioKind.DynamicProbe; return true;
                case "dynamic_crossing_probe": kind = DiffDriveScenarioKind.DynamicCrossingProbe; return true;
                case "dynamic_clear": kind = DiffDriveScenarioKind.DynamicClear; return true;
                default: return false;
            }
        }

        static readonly DiffDriveScenarioObject[] NoObjects = new DiffDriveScenarioObject[0];

        // シナリオA の障害物（すべて直方体、高さ 0.40 m）。
        // 高さは超音波の取り付け条件で正面検出が難しくなる低さ
        // （前方 0.5 m で約 0.13 m）を十分に上回る値（登録文書）。
        static readonly DiffDriveScenarioObject[] ObstacleObjects =
        {
            new DiffDriveScenarioObject { name = "A1", kind = "box", center = new Vector2(0.55f, -0.55f), size = new Vector2(0.40f, 0.40f), height = 0.40f },
            new DiffDriveScenarioObject { name = "A2", kind = "box", center = new Vector2(-0.55f, 0.55f), size = new Vector2(0.40f, 0.40f), height = 0.40f },
            new DiffDriveScenarioObject { name = "A3", kind = "box", center = new Vector2(1.60f, 0.10f), size = new Vector2(0.30f, 0.30f), height = 0.40f },
            new DiffDriveScenarioObject { name = "A4", kind = "box", center = new Vector2(-1.60f, -0.15f), size = new Vector2(0.30f, 0.30f), height = 0.40f },
            new DiffDriveScenarioObject { name = "A5", kind = "box", center = new Vector2(0.10f, 1.60f), size = new Vector2(0.30f, 0.30f), height = 0.40f },
        };

        // シナリオB の間仕切り（すべて厚さ 0.10 m・高さ 1.0 m）。
        // P1a と P1b の間の x (0.20, 1.10) がドア開口 D1、
        // P3 の東端と P2 の西面の間の x (-1.25, -0.65) がドア開口 D2。
        static readonly DiffDriveScenarioObject[] HouseObjects =
        {
            new DiffDriveScenarioObject { name = "P1a", kind = "partition", center = new Vector2(-0.90f, 0.50f), size = new Vector2(2.20f, 0.10f), height = 1.0f },
            new DiffDriveScenarioObject { name = "P1b", kind = "partition", center = new Vector2(1.55f, 0.50f), size = new Vector2(0.90f, 0.10f), height = 1.0f },
            new DiffDriveScenarioObject { name = "P2", kind = "partition", center = new Vector2(-0.60f, -1.55f), size = new Vector2(0.10f, 0.90f), height = 1.0f },
            new DiffDriveScenarioObject { name = "P3", kind = "partition", center = new Vector2(-1.625f, -1.10f), size = new Vector2(0.75f, 0.10f), height = 1.0f },
        };

        // 動的シナリオの検証用定義（正本 dynamic.yaml）。
        static readonly DiffDriveScenarioObject[] DynamicObjects =
        {
            new DiffDriveScenarioObject
            {
                name = "B1", kind = "box", center = new Vector2(1.20f, -1.20f),
                size = new Vector2(0.30f, 0.30f), height = 0.40f, initiallyHidden = true,
            },
        };

        static readonly DiffDriveScenarioActor[] DynamicActors =
        {
            new DiffDriveScenarioActor
            {
                name = "M1", kind = "box", size = new Vector2(0.30f, 0.30f), height = 0.40f,
                waypoints = new[]
                {
                    new DiffDriveScenarioWaypoint { at = new Vector2(-1.50f, 0.80f) },
                    new DiffDriveScenarioWaypoint { at = new Vector2(1.50f, 0.80f), dwell = 2.0f },
                },
                speed = 0.25f,
                mode = DiffDriveScenarioActorMode.Pingpong,
                faceMotion = true,
                start = new DiffDriveScenarioActorStart { kind = DiffDriveScenarioActorStartKind.AtStart },
            },
        };

        // プレイヤー起動・配備・記録開始より後に発火するよう 120.0 s に置く。
        static readonly DiffDriveScenarioEvent[] DynamicEvents =
        {
            new DiffDriveScenarioEvent
            {
                name = "E1",
                trigger = new DiffDriveScenarioTrigger { kind = DiffDriveScenarioTriggerKind.Time, at = 120.0f },
                actions = new[]
                {
                    new DiffDriveScenarioAction { kind = DiffDriveScenarioActionKind.Show, target = "B1" },
                },
            },
        };

        // 未実走要素の試験シナリオ（正本 dynamic_probe.yaml）。既存 dynamic は
        // 確認済み範囲の基準として残す。省略項目は設計の既定値
        // （face_motion は true、initially_hidden は false）で複写する。
        // B1 は開始時から表示し、E_REPEAT の冪等な show の対象にする。
        static readonly DiffDriveScenarioObject[] DynamicProbeObjects =
        {
            new DiffDriveScenarioObject
            {
                name = "B1", kind = "box", center = new Vector2(-0.55f, -0.55f),
                size = new Vector2(0.20f, 0.20f), height = 0.40f,
            },
        };

        static readonly DiffDriveScenarioActor[] DynamicProbeActors =
        {
            // 自車接近で開始する once。区間速度の上書き・dwell・
            // 進行方向を向かない固定の向きを含む。
            new DiffDriveScenarioActor
            {
                name = "T1", kind = "box", size = new Vector2(0.20f, 0.20f), height = 0.40f,
                waypoints = new[]
                {
                    new DiffDriveScenarioWaypoint { at = new Vector2(0.55f, -0.55f) },
                    new DiffDriveScenarioWaypoint
                    {
                        at = new Vector2(0.55f, 0.0f), hasSpeed = true, speed = 0.10f, dwell = 3.0f,
                    },
                    new DiffDriveScenarioWaypoint { at = new Vector2(0.55f, 0.55f) },
                },
                speed = 0.20f,
                mode = DiffDriveScenarioActorMode.Once,
                hasInitialYaw = true,
                initialYaw = 0.7f,
                faceMotion = false,
                start = new DiffDriveScenarioActorStart
                {
                    kind = DiffDriveScenarioActorStartKind.Triggered,
                    trigger = new DiffDriveScenarioTrigger
                    {
                        kind = DiffDriveScenarioTriggerKind.EgoWithin,
                        center = new Vector2(1.2f, 0.0f), radius = 0.25f,
                    },
                },
            },
            // show で出現して矩形を周回し、後の hide で消える hidden / loop。
            new DiffDriveScenarioActor
            {
                name = "H1", kind = "box", size = new Vector2(0.20f, 0.20f), height = 0.40f,
                waypoints = new[]
                {
                    new DiffDriveScenarioWaypoint { at = new Vector2(-0.65f, 0.65f) },
                    new DiffDriveScenarioWaypoint { at = new Vector2(-0.25f, 0.65f) },
                    new DiffDriveScenarioWaypoint { at = new Vector2(-0.25f, 0.25f) },
                    new DiffDriveScenarioWaypoint { at = new Vector2(-0.65f, 0.25f) },
                },
                speed = 0.20f,
                mode = DiffDriveScenarioActorMode.Loop,
                faceMotion = true,
                start = new DiffDriveScenarioActorStart { kind = DiffDriveScenarioActorStartKind.Hidden },
            },
            // ドア開口 D1 のパネル。先頭が閉位置、2 点目が開位置で、
            // 運動は set_door でのみ始まる（DiffDriveDoorPanelMotion）。
            new DiffDriveScenarioActor
            {
                name = "DP1", kind = "box", size = new Vector2(0.40f, 0.06f), height = 1.0f,
                waypoints = new[]
                {
                    new DiffDriveScenarioWaypoint { at = new Vector2(0.0f, -0.65f) },
                    new DiffDriveScenarioWaypoint { at = new Vector2(0.45f, -0.65f) },
                },
                speed = 0.15f,
                mode = DiffDriveScenarioActorMode.Once,
                faceMotion = true,
                start = new DiffDriveScenarioActorStart { kind = DiffDriveScenarioActorStartKind.AtStart },
            },
        };

        static readonly DiffDriveScenarioDoorway[] DynamicProbeDoorways =
        {
            new DiffDriveScenarioDoorway
            {
                name = "D1", rect = new Vector4(-0.20f, -0.68f, 0.20f, -0.62f), panel = "DP1",
            },
        };

        // 1 イベント 1 action とし、記録のイベント名から対象を一意に引けるようにする。
        // ego_within の円は地図化経路（±1.2 m の正方形）の通過点に置く。
        // E_REPEAT は記録開始後に余裕を取った時刻から、表示済み B1 への
        // 冪等な show を繰り返す。
        static readonly DiffDriveScenarioEvent[] DynamicProbeEvents =
        {
            new DiffDriveScenarioEvent
            {
                name = "E_SHOW_H1",
                trigger = new DiffDriveScenarioTrigger
                {
                    kind = DiffDriveScenarioTriggerKind.EgoWithin,
                    center = new Vector2(1.2f, 1.2f), radius = 0.25f,
                },
                actions = new[]
                {
                    new DiffDriveScenarioAction { kind = DiffDriveScenarioActionKind.Show, target = "H1" },
                },
            },
            new DiffDriveScenarioEvent
            {
                name = "E_OPEN_D1",
                trigger = new DiffDriveScenarioTrigger
                {
                    kind = DiffDriveScenarioTriggerKind.EgoWithin,
                    center = new Vector2(-1.2f, 1.2f), radius = 0.25f,
                },
                actions = new[]
                {
                    new DiffDriveScenarioAction
                    {
                        kind = DiffDriveScenarioActionKind.SetDoor, doorway = "D1", open = true,
                    },
                },
            },
            new DiffDriveScenarioEvent
            {
                name = "E_HIDE_H1",
                trigger = new DiffDriveScenarioTrigger
                {
                    kind = DiffDriveScenarioTriggerKind.EgoWithin,
                    center = new Vector2(-1.2f, -1.2f), radius = 0.25f,
                },
                actions = new[]
                {
                    new DiffDriveScenarioAction { kind = DiffDriveScenarioActionKind.Hide, target = "H1" },
                },
            },
            new DiffDriveScenarioEvent
            {
                name = "E_CLOSE_D1",
                trigger = new DiffDriveScenarioTrigger
                {
                    kind = DiffDriveScenarioTriggerKind.EgoWithin,
                    center = new Vector2(1.2f, -1.2f), radius = 0.25f,
                },
                actions = new[]
                {
                    new DiffDriveScenarioAction
                    {
                        kind = DiffDriveScenarioActionKind.SetDoor, doorway = "D1", open = false,
                    },
                },
            },
            new DiffDriveScenarioEvent
            {
                name = "E_REPEAT",
                trigger = new DiffDriveScenarioTrigger { kind = DiffDriveScenarioTriggerKind.Time, at = 120.0f },
                actions = new[]
                {
                    new DiffDriveScenarioAction { kind = DiffDriveScenarioActionKind.Show, target = "B1" },
                },
                hasRepeatEvery = true,
                repeatEvery = 30.0f,
            },
        };

        // 到達中の横断の試験シナリオ（正本 dynamic_crossing_probe.yaml）。
        // 合否候補Bの前段の基準なし観測で、閾値・合否・有効条件は持たない。
        // objects / doorways は無く、地図化経路と到達ゴールは sim 側だけで
        // 駆動する。省略項目は設計の既定値（face_motion は true）で複写する。
        static readonly DiffDriveScenarioActor[] DynamicCrossingProbeActors =
        {
            // show まで非表示で、出現後に一度だけ対角を横切る。
            new DiffDriveScenarioActor
            {
                name = "X1", kind = "box", size = new Vector2(0.20f, 0.20f), height = 0.40f,
                waypoints = new[]
                {
                    new DiffDriveScenarioWaypoint { at = new Vector2(0.45f, 1.15f) },
                    new DiffDriveScenarioWaypoint { at = new Vector2(1.15f, 0.45f) },
                },
                speed = 0.15f,
                mode = DiffDriveScenarioActorMode.Once,
                faceMotion = true,
                start = new DiffDriveScenarioActorStart { kind = DiffDriveScenarioActorStartKind.Hidden },
            },
        };

        // ego_within は 1 回だけ発火し、hidden アクターへの show が
        // 表示と運動開始を行う（DiffDriveDynamicRuntime）。
        static readonly DiffDriveScenarioEvent[] DynamicCrossingProbeEvents =
        {
            new DiffDriveScenarioEvent
            {
                name = "E_SHOW_X1",
                trigger = new DiffDriveScenarioTrigger
                {
                    kind = DiffDriveScenarioTriggerKind.EgoWithin,
                    center = new Vector2(0.35f, 0.35f), radius = 0.15f,
                },
                actions = new[]
                {
                    new DiffDriveScenarioAction { kind = DiffDriveScenarioActionKind.Show, target = "X1" },
                },
            },
        };

        // 経路を塞がない動く物体がある環境の正式計測シナリオ
        // （正本 dynamic_clear.yaml）。合否なしの試験ではなく、基準の所在は
        // diff-drive-robot 側の計測前登録。objects / doorways /
        // events は無く、省略項目は設計の既定値（face_motion は true、
        // dwell なし、initial_yaw なし）で複写する。
        static readonly DiffDriveScenarioActor[] DynamicClearActors =
        {
            // 開始時から表示され、部屋の北側を往復する。
            new DiffDriveScenarioActor
            {
                name = "A1", kind = "box", size = new Vector2(0.20f, 0.20f), height = 0.40f,
                waypoints = new[]
                {
                    new DiffDriveScenarioWaypoint { at = new Vector2(-0.50f, 1.75f) },
                    new DiffDriveScenarioWaypoint { at = new Vector2(0.50f, 1.75f) },
                },
                speed = 0.15f,
                mode = DiffDriveScenarioActorMode.Pingpong,
                faceMotion = true,
                start = new DiffDriveScenarioActorStart { kind = DiffDriveScenarioActorStartKind.AtStart },
            },
        };

        public static IReadOnlyList<DiffDriveScenarioActor> ActorsFor(DiffDriveScenarioKind kind)
        {
            switch (kind)
            {
                case DiffDriveScenarioKind.Dynamic: return DynamicActors;
                case DiffDriveScenarioKind.DynamicProbe: return DynamicProbeActors;
                case DiffDriveScenarioKind.DynamicCrossingProbe: return DynamicCrossingProbeActors;
                case DiffDriveScenarioKind.DynamicClear: return DynamicClearActors;
                default: return Array.Empty<DiffDriveScenarioActor>();
            }
        }

        public static IReadOnlyList<DiffDriveScenarioEvent> EventsFor(DiffDriveScenarioKind kind)
        {
            switch (kind)
            {
                case DiffDriveScenarioKind.Dynamic: return DynamicEvents;
                case DiffDriveScenarioKind.DynamicProbe: return DynamicProbeEvents;
                case DiffDriveScenarioKind.DynamicCrossingProbe: return DynamicCrossingProbeEvents;
                default: return Array.Empty<DiffDriveScenarioEvent>();
            }
        }

        public static IReadOnlyList<DiffDriveScenarioDoorway> DoorwaysFor(DiffDriveScenarioKind kind) =>
            kind == DiffDriveScenarioKind.DynamicProbe
                ? DynamicProbeDoorways
                : Array.Empty<DiffDriveScenarioDoorway>();

        /// <summary>シナリオに属する物体の定義一覧。素の部屋は空。</summary>
        public static IReadOnlyList<DiffDriveScenarioObject> ObjectsFor(DiffDriveScenarioKind kind)
        {
            switch (kind)
            {
                case DiffDriveScenarioKind.Obstacles: return ObstacleObjects;
                case DiffDriveScenarioKind.House: return HouseObjects;
                case DiffDriveScenarioKind.Dynamic: return DynamicObjects;
                case DiffDriveScenarioKind.DynamicProbe: return DynamicProbeObjects;
                default: return NoObjects;
            }
        }
    }
}
