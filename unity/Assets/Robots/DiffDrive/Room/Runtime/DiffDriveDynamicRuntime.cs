// 動的アクターの配置更新とイベント適用。正本は diff-drive-robot の
// docs/psim-lsim-dynamic-scenarios-design.md。
using System;
using System.Collections.Generic;
using Robots.DiffDrive;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    // センサーが物理ステップ内で Raycast する前にコライダーを更新する。
    [DefaultExecutionOrder(-100)]
    public sealed class DiffDriveDynamicRuntime : MonoBehaviour
    {
        const string EventsTopic = "/sim/events";

        sealed class ActorState
        {
            public DiffDriveScenarioActor definition;
            public Transform transform;
            public DiffDriveActorTrack track;
            public DiffDriveDoorPanelMotion panel;
            public string topic;
            public double? startTime;
        }

        [Serializable]
        sealed class FiredEvent
        {
            public string name;
            public double sim_time;
            public string trigger;
            public string[] actions;
        }

        [SerializeField, Tooltip("シーン生成時に選んだ動的シナリオ")]
        DiffDriveScenarioKind m_Scenario;

        readonly Dictionary<string, Transform> m_Targets = new Dictionary<string, Transform>();
        readonly Dictionary<string, ActorState> m_Actors = new Dictionary<string, ActorState>();
        readonly Dictionary<string, string> m_PanelNamesByDoorway = new Dictionary<string, string>();
        IReadOnlyList<DiffDriveScenarioEvent> m_Events;
        int[] m_FiredCounts;
        Transform m_Ego;
        ROSConnection m_Ros;
        int m_Step;
        int m_StepsPerPublish;

        public void Configure(DiffDriveScenarioKind scenario)
        {
            m_Scenario = scenario;
        }

        void Start()
        {
            m_Events = DiffDriveScenario.EventsFor(m_Scenario);
            EnsureSupportedEvents(m_Events);

            var room = GetComponent<DiffDriveRoom>();
            IndexChildren(room.scenarioObjects);
            IndexChildren(room.scenarioActors);
            m_Ego = FindObjectOfType<DiffDriveTruthPublisher>()?.Target;

            foreach (var doorway in DiffDriveScenario.DoorwaysFor(m_Scenario))
            {
                if (!string.IsNullOrEmpty(doorway.panel))
                    m_PanelNamesByDoorway.Add(doorway.name, doorway.panel);
            }

            var panelNames = new HashSet<string>(m_PanelNamesByDoorway.Values);
            foreach (var actor in DiffDriveScenario.ActorsFor(m_Scenario))
            {
                var panel = panelNames.Contains(actor.name)
                    ? new DiffDriveDoorPanelMotion(actor.waypoints[0].at, actor.waypoints[1].at, actor.speed)
                    : null;
                var state = new ActorState
                {
                    definition = actor,
                    transform = m_Targets[actor.name],
                    panel = panel,
                    track = panel == null ? new DiffDriveActorTrack(actor) : null,
                    topic = "/sim/truth/actor/" + actor.name,
                };
                if (actor.start.kind == DiffDriveScenarioActorStartKind.AtStart)
                    state.startTime = 0.0;
                m_Actors.Add(actor.name, state);
            }

            m_FiredCounts = new int[m_Events.Count];
            m_StepsPerPublish = DiffDriveTimeMath.StepsPerPublish(
                DiffDriveTruthMath.DefaultPublishRateHz, Time.fixedDeltaTime);

            m_Ros = FindObjectOfType<ROSConnection>();
            if (m_Ros == null)
                return;

            foreach (var actor in m_Actors.Values)
                m_Ros.RegisterPublisher<PoseStampedMsg>(actor.topic, 10, false);
            m_Ros.RegisterPublisher<StringMsg>(EventsTopic, 10, false);
        }

        /// <summary>
        /// 骨格のみで意味が確定していない set_environment を、
        /// 警告のみで無視せず実行開始時点で拒否する。
        /// </summary>
        public static void EnsureSupportedEvents(
            IReadOnlyList<DiffDriveScenarioEvent> events)
        {
            foreach (var scenarioEvent in events)
            {
                if (scenarioEvent.actions == null)
                    continue;
                foreach (var action in scenarioEvent.actions)
                {
                    if (action.kind == DiffDriveScenarioActionKind.SetEnvironment)
                        throw new NotSupportedException(
                            $"[DiffDrive] set_environment is unsupported " +
                            $"(event={scenarioEvent.name}, key={action.key})");
                }
            }
        }

        void IndexChildren(Transform container)
        {
            if (container == null)
                return;

            foreach (Transform child in container)
                m_Targets.Add(child.name, child);
        }

        void FixedUpdate()
        {
            // /sim/reset で巻き戻らない時刻契約に合わせ、開始時刻と発火状態を維持する。
            double now = Time.fixedTimeAsDouble;
            Vector2? egoPosition = null;
            if (m_Ego != null)
            {
                var position = m_Ego.position;
                DiffDriveTruthMath.RosPosition(position.x, position.z, out double x, out double y);
                egoPosition = new Vector2((float)x, (float)y);
            }

            for (int i = 0; i < m_Events.Count; i++)
            {
                var scenarioEvent = m_Events[i];
                double repeatEvery = scenarioEvent.hasRepeatEvery ? scenarioEvent.repeatEvery : 0.0;
                if (!IsDue(scenarioEvent.trigger, now, repeatEvery, m_FiredCounts[i], egoPosition))
                    continue;

                m_FiredCounts[i]++;
                Fire(scenarioEvent, now);
            }

            bool publish = m_Step++ % m_StepsPerPublish == 0 && m_Ros != null;
            foreach (var actor in m_Actors.Values)
            {
                if (actor.panel == null && !actor.startTime.HasValue &&
                    actor.definition.start.kind == DiffDriveScenarioActorStartKind.Triggered &&
                    IsDue(actor.definition.start.trigger, now, 0.0, 0, egoPosition))
                    actor.startTime = now;

                if (actor.panel != null)
                    actor.panel.Advance(Time.fixedDeltaTime);
                if (!actor.transform.gameObject.activeInHierarchy)
                    continue;

                if (actor.panel != null)
                {
                    SetPose(actor.transform, actor.panel.Position, actor.definition.height, PanelYaw(actor.definition));
                }
                else if (actor.startTime.HasValue)
                {
                    actor.track.PoseAt(now - actor.startTime.Value, out var position, out float yaw, out _);
                    SetPose(actor.transform, position, actor.definition.height, yaw);
                }
                if (publish)
                    PublishTruth(actor, now);
            }

            Physics.SyncTransforms();
        }

        static bool IsDue(DiffDriveScenarioTrigger trigger, double now, double repeatEvery,
            int firedCount, Vector2? egoPosition)
        {
            if (trigger.kind == DiffDriveScenarioTriggerKind.Time)
                return DiffDriveTriggerMath.TimeDue(trigger.at, repeatEvery, now, firedCount);
            return firedCount == 0 && egoPosition.HasValue &&
                DiffDriveTriggerMath.EgoWithin(trigger.center, trigger.radius, egoPosition.Value);
        }

        void Fire(DiffDriveScenarioEvent scenarioEvent, double now)
        {
            var actions = new string[scenarioEvent.actions.Length];
            for (int i = 0; i < actions.Length; i++)
                actions[i] = Apply(scenarioEvent.actions[i], now);

            string json = JsonUtility.ToJson(new FiredEvent
            {
                name = scenarioEvent.name,
                sim_time = now,
                trigger = scenarioEvent.trigger.kind == DiffDriveScenarioTriggerKind.Time ? "time" : "ego_within",
                actions = actions,
            });
            Debug.Log($"[DiffDrive] event {json}");
            if (m_Ros != null)
                m_Ros.Publish(EventsTopic, new StringMsg(json));
        }

        string Apply(DiffDriveScenarioAction action, double now)
        {
            switch (action.kind)
            {
                case DiffDriveScenarioActionKind.Show:
                    m_Targets[action.target].gameObject.SetActive(true);
                    if (m_Actors.TryGetValue(action.target, out var actor) &&
                        actor.definition.start.kind == DiffDriveScenarioActorStartKind.Hidden)
                        actor.startTime = now;
                    return "show";
                case DiffDriveScenarioActionKind.Hide:
                    m_Targets[action.target].gameObject.SetActive(false);
                    return "hide";
                case DiffDriveScenarioActionKind.SetDoor:
                    if (m_PanelNamesByDoorway.TryGetValue(action.doorway, out var panelName))
                        m_Actors[panelName].panel.SetOpen(action.open);
                    return "set_door";
                case DiffDriveScenarioActionKind.SetEnvironment:
                    throw new NotSupportedException(
                        $"[DiffDrive] set_environment is unsupported (key={action.key})");
                default:
                    throw new ArgumentOutOfRangeException(nameof(action));
            }
        }

        internal static float PanelYaw(DiffDriveScenarioActor actor) =>
            actor.hasInitialYaw ? actor.initialYaw : 0f;

        internal static void SetPose(Transform target, Vector2 position, float height, float yaw)
        {
            target.localPosition = new Vector3(-position.y, height * 0.5f, position.x);
            target.localRotation = Quaternion.Euler(0f, -yaw * Mathf.Rad2Deg, 0f);
        }

        void PublishTruth(ActorState actor, double now)
        {
            var position = actor.transform.position;
            var forward = actor.transform.forward;
            DiffDriveTruthMath.RosPosition(position.x, position.z, out double x, out double y);
            double yaw = DiffDriveTruthMath.RosYaw(forward.x, forward.z);
            DiffDriveTruthMath.RosQuaternion(yaw, out double qx, out double qy, out double qz, out double qw);

            var header = new HeaderMsg
            {
                stamp = DiffDriveTimeMath.CreateTimeMsg(now),
                frame_id = DiffDriveTruthMath.DefaultFrameId,
            };
            m_Ros.Publish(actor.topic, new PoseStampedMsg(header,
                new PoseMsg(new PointMsg(x, y, 0.0), new QuaternionMsg(qx, qy, qz, qw))));
        }
    }
}
