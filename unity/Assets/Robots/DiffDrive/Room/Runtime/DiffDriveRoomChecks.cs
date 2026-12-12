// 部屋の内寸、壁の配置、床上面、マーカー、シナリオ物体を確認する。
// Editor の検証メニューと EditMode テストから同じ条件を使う。
using UnityEngine;

namespace Robots.DiffDrive.Room
{
    public static class DiffDriveRoomChecks
    {
        public const float Tolerance = 0.0005f;

        public static bool TryValidate(DiffDriveRoom room, out string error)
        {
            if (room == null) { error = "DiffDriveRoom がありません"; return false; }
            if (!room.dimensions.TryValidate(out error)) return false;
            if (!CheckPart(room.floor, room, DiffDriveRoomBuilder.FloorName, out error)) return false;
            if (!CheckPart(room.northWall, room, DiffDriveRoomBuilder.NorthWallName, out error)) return false;
            if (!CheckPart(room.southWall, room, DiffDriveRoomBuilder.SouthWallName, out error)) return false;
            if (!CheckPart(room.eastWall, room, DiffDriveRoomBuilder.EastWallName, out error)) return false;
            if (!CheckPart(room.westWall, room, DiffDriveRoomBuilder.WestWallName, out error)) return false;
            if (room.landmarks == null) { error = "Landmarks が未設定です"; return false; }
            if (room.landmarks.parent != room.transform) { error = "Landmarks が部屋の子ではありません"; return false; }
            if (room.landmarks.Find("Landmark_NorthEast") == null ||
                room.landmarks.Find("Landmark_NorthWest") == null ||
                room.landmarks.Find("Landmark_SouthEast") == null ||
                room.landmarks.Find("Landmark_SouthWest") == null)
            {
                error = "四隅マーカーのいずれかがありません";
                return false;
            }
            if (room.landmarks.Find(DiffDriveRoomBuilder.StartLineName) == null) { error = "StartLine がありません"; return false; }
            if (!CheckScenario(room, out error)) return false;

            float floorTop = room.floor.localPosition.y + room.floor.localScale.y * 0.5f;
            if (Mathf.Abs(floorTop) > Tolerance) { error = "床の上面が y=0 ではありません"; return false; }

            float northInner = room.northWall.localPosition.z - room.northWall.localScale.z * 0.5f;
            float southInner = room.southWall.localPosition.z + room.southWall.localScale.z * 0.5f;
            float eastInner = room.eastWall.localPosition.x - room.eastWall.localScale.x * 0.5f;
            float westInner = room.westWall.localPosition.x + room.westWall.localScale.x * 0.5f;
            if (Mathf.Abs(northInner - room.dimensions.innerDepth * 0.5f) > Tolerance) { error = "北壁の内面位置が innerDepth と一致しません"; return false; }
            if (Mathf.Abs(southInner + room.dimensions.innerDepth * 0.5f) > Tolerance) { error = "南壁の内面位置が innerDepth と一致しません"; return false; }
            if (Mathf.Abs(eastInner - room.dimensions.innerWidth * 0.5f) > Tolerance) { error = "東壁の内面位置が innerWidth と一致しません"; return false; }
            if (Mathf.Abs(westInner + room.dimensions.innerWidth * 0.5f) > Tolerance) { error = "西壁の内面位置が innerWidth と一致しません"; return false; }
            if (room.northWall.GetComponent<Collider>() == null ||
                room.southWall.GetComponent<Collider>() == null ||
                room.eastWall.GetComponent<Collider>() == null ||
                room.westWall.GetComponent<Collider>() == null ||
                room.floor.GetComponent<Collider>() == null)
            {
                error = "床または壁に Collider がありません";
                return false;
            }
            error = null;
            return true;
        }

        static bool CheckPart(Transform part, DiffDriveRoom room, string expectedName, out string error)
        {
            if (part == null) { error = expectedName + " が未設定です"; return false; }
            if (part.parent != room.transform) { error = expectedName + " が部屋の子ではありません"; return false; }
            if (part.name != expectedName) { error = "名前が " + expectedName + " ではありません"; return false; }
            error = null;
            return true;
        }

        /// <summary>
        /// シナリオの物体が定義（DiffDriveScenario）と一致するか確認する。
        /// 素の部屋（Plain）では物体の親がないことが条件になる。
        /// 生成物の Unity 座標をシステム共通の変換（Unity = (-map y, ·, map x)）
        /// で map フレームへ戻してから、定義と比較する。
        /// </summary>
        static bool CheckScenario(DiffDriveRoom room, out string error)
        {
            var defs = DiffDriveScenario.ObjectsFor(room.scenario);
            if (defs.Count == 0)
            {
                if (room.scenarioObjects != null) { error = "素の部屋なのに ScenarioObjects があります"; return false; }
                error = null;
                return true;
            }
            if (room.scenarioObjects == null) { error = "ScenarioObjects が未設定です"; return false; }
            if (room.scenarioObjects.parent != room.transform) { error = "ScenarioObjects が部屋の子ではありません"; return false; }
            if (room.scenarioObjects.name != DiffDriveRoomBuilder.ScenarioObjectsName) { error = "名前が ScenarioObjects ではありません"; return false; }
            if (room.scenarioObjects.childCount != defs.Count)
            {
                error = $"シナリオ物体の数が定義と一致しません（生成 {room.scenarioObjects.childCount}、定義 {defs.Count}）";
                return false;
            }
            foreach (var def in defs)
            {
                var part = room.scenarioObjects.Find(def.name);
                if (part == null) { error = $"シナリオ物体 {def.name} がありません"; return false; }
                // Unity 座標を map フレームへ戻す（中心は x = z, y = -x、
                // 寸法も軸を戻す）
                float mapCenterX = part.localPosition.z;
                float mapCenterY = -part.localPosition.x;
                float mapSizeX = part.localScale.z;
                float mapSizeY = part.localScale.x;
                if (Mathf.Abs(mapCenterX - def.center.x) > Tolerance ||
                    Mathf.Abs(part.localPosition.y - def.height * 0.5f) > Tolerance ||
                    Mathf.Abs(mapCenterY - def.center.y) > Tolerance)
                {
                    error = $"シナリオ物体 {def.name} の位置が定義と一致しません";
                    return false;
                }
                if (Mathf.Abs(mapSizeX - def.size.x) > Tolerance ||
                    Mathf.Abs(part.localScale.y - def.height) > Tolerance ||
                    Mathf.Abs(mapSizeY - def.size.y) > Tolerance)
                {
                    error = $"シナリオ物体 {def.name} の寸法が定義と一致しません";
                    return false;
                }
                if (part.GetComponent<Collider>() == null) { error = $"シナリオ物体 {def.name} に Collider がありません"; return false; }
            }
            error = null;
            return true;
        }
    }
}
