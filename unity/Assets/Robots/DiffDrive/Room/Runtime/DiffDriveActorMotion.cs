// 動的アクターの運動と発火条件。正本は diff-drive-robot の
// docs/psim-lsim-dynamic-scenarios-design.md。
using System;
using System.Collections.Generic;
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    public sealed class DiffDriveActorTrack
    {
        readonly struct Segment
        {
            public readonly Vector2 from;
            public readonly Vector2 to;
            public readonly double start;
            public readonly double arrival;
            public readonly double end;
            public readonly float yaw;

            public Segment(Vector2 from, DiffDriveScenarioWaypoint to, double start, float speed, float yaw)
            {
                this.from = from;
                this.to = to.at;
                this.start = start;
                arrival = start + (double)Vector2.Distance(from, to.at) / speed;
                end = arrival + to.dwell;
                this.yaw = yaw;
            }
        }

        readonly List<Segment> m_Segments = new List<Segment>();
        readonly Vector2 m_First;
        readonly float m_InitialYaw;
        readonly float m_FirstMotionYaw;
        readonly bool m_FaceMotion;
        readonly bool m_Repeat;
        readonly double m_InitialDwell;
        double m_Duration;

        public DiffDriveActorTrack(DiffDriveScenarioActor actor)
        {
            var waypoints = actor.waypoints;
            m_First = waypoints[0].at;
            m_FirstMotionYaw = FirstMotionYaw(waypoints);
            m_InitialYaw = actor.hasInitialYaw ? actor.initialYaw : m_FirstMotionYaw;
            m_FaceMotion = actor.faceMotion && waypoints.Length > 1;
            m_Repeat = actor.mode != DiffDriveScenarioActorMode.Once;
            m_InitialDwell = waypoints[0].dwell;

            float yaw = m_FirstMotionYaw;
            for (int i = 1; i < waypoints.Length; i++)
                AddSegment(waypoints[i - 1].at, waypoints[i], actor.speed, ref yaw);

            // 復路も到着点の速度と dwell を使う。先頭点での停止は
            // 最初だけ別に扱い、繰り返し中は復路の向きを維持する。
            if (waypoints.Length > 1 && actor.mode == DiffDriveScenarioActorMode.Loop)
                AddSegment(waypoints[waypoints.Length - 1].at, waypoints[0], actor.speed, ref yaw);
            if (actor.mode == DiffDriveScenarioActorMode.Pingpong)
            {
                for (int i = waypoints.Length - 2; i >= 0; i--)
                    AddSegment(waypoints[i + 1].at, waypoints[i], actor.speed, ref yaw);
            }
        }

        internal static float InitialYaw(DiffDriveScenarioActor actor) =>
            actor.hasInitialYaw ? actor.initialYaw : FirstMotionYaw(actor.waypoints);

        static float FirstMotionYaw(DiffDriveScenarioWaypoint[] waypoints)
        {
            for (int i = 1; i < waypoints.Length; i++)
            {
                var delta = waypoints[i].at - waypoints[i - 1].at;
                if (delta.sqrMagnitude > 0f)
                    return (float)Math.Atan2(delta.y, delta.x);
            }
            return 0f;
        }

        void AddSegment(Vector2 from, DiffDriveScenarioWaypoint to, float speed, ref float yaw)
        {
            var delta = to.at - from;
            if (delta.sqrMagnitude > 0f)
                yaw = (float)Math.Atan2(delta.y, delta.x);
            var segment = new Segment(from, to, m_Duration, to.hasSpeed ? to.speed : speed, yaw);
            m_Segments.Add(segment);
            m_Duration = segment.end;
        }

        public void PoseAt(double elapsed, out Vector2 position, out float yaw, out bool finished)
        {
            position = m_First;
            yaw = m_FaceMotion ? m_FirstMotionYaw : m_InitialYaw;
            finished = false;
            if (elapsed < m_InitialDwell)
                return;

            double time = elapsed - m_InitialDwell;
            if (m_Repeat && m_Duration > 0.0)
                time %= m_Duration;

            foreach (var segment in m_Segments)
            {
                position = segment.to;
                yaw = m_FaceMotion ? segment.yaw : m_InitialYaw;
                if (time < segment.arrival)
                {
                    float fraction = (float)((time - segment.start) / (segment.arrival - segment.start));
                    position = Vector2.Lerp(segment.from, segment.to, fraction);
                    return;
                }
                if (time < segment.end)
                    return;
            }
            finished = !m_Repeat;
        }
    }

    public sealed class DiffDriveDoorPanelMotion
    {
        readonly Vector2 m_ClosedPosition;
        readonly Vector2 m_OpenPosition;
        readonly float m_Speed;

        public DiffDriveDoorPanelMotion(Vector2 closedPosition, Vector2 openPosition, float speed)
        {
            m_ClosedPosition = closedPosition;
            m_OpenPosition = openPosition;
            m_Speed = speed;
            Position = closedPosition;
        }

        public Vector2 Position { get; private set; }
        public bool IsOpen { get; private set; }
        Vector2 Target => IsOpen ? m_OpenPosition : m_ClosedPosition;
        public bool IsMoving => !Position.Equals(Target);

        public void SetOpen(bool open) => IsOpen = open;

        public void Advance(double dt)
        {
            if (dt > 0.0 && IsMoving)
                Position = Vector2.MoveTowards(Position, Target, (float)(m_Speed * dt));
        }
    }

    public static class DiffDriveTriggerMath
    {
        public static bool TimeDue(double at, double repeatEvery, double now, int firedCount)
        {
            return firedCount == 0 ? now >= at :
                repeatEvery > 0.0 && now >= at + firedCount * repeatEvery;
        }

        public static bool EgoWithin(Vector2 center, float radius, Vector2 egoPosition) =>
            radius >= 0f && (egoPosition - center).sqrMagnitude <= radius * radius;
    }
}
