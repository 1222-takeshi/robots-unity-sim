// DiffDrive の /sim/reset 受け手（docs/sim_common/sim_reset.md の共通手順）。
// 車体の姿勢と車輪・モーターモデルの状態、仮想 Pico の内部状態を、
// シーン開始時の初期状態へ戻す。/clock は共通手順の約束どおり巻き戻さない
// （DiffDriveClockPublisher には触らない）。
using System.Collections;
using UnityEngine;
using Robots.SimCommon;
using Robots.DiffDrive.Vehicle;

namespace Robots.DiffDrive
{
    public sealed class DiffDriveSimResetTarget : SimResetTarget
    {
        [Tooltip("リセットする車体。空なら同じ GameObject・親の順に探す")]
        public DiffDriveVehicle vehicle;
        [Tooltip("リセットする仮想 Pico。空なら同じ GameObject・親の順に探す")]
        public VirtualPicoBehaviour pico;
        [Tooltip("実測フィードバックのアダプタ。空なら同じ GameObject・親の順に探す")]
        public DiffDriveVehicleAdapter adapter;

        Vector3 m_InitialLocalPosition;
        Quaternion m_InitialLocalRotation;
        bool m_HasInitialPose;

        void Awake()
        {
            ResolveReferences();
            CaptureInitialPose();
        }

        /// <summary>初期姿勢として現在の車体姿勢を覚え直す（生成直後など、動き出す前に呼ぶ）。</summary>
        public void CaptureInitialPose()
        {
            ResolveReferences();
            if (vehicle == null) return;
            m_InitialLocalPosition = vehicle.transform.localPosition;
            m_InitialLocalRotation = vehicle.transform.localRotation;
            m_HasInitialPose = true;
        }

        public override IEnumerator OnReset()
        {
            ResolveReferences();
            if (vehicle != null)
            {
                if (!m_HasInitialPose) CaptureInitialPose();
                vehicle.transform.localPosition = m_InitialLocalPosition;
                vehicle.transform.localRotation = m_InitialLocalRotation;
                // 車輪の積分角・モーターモデルの実際の角速度・指令を初期化し、YawRad を姿勢へ同期する
                vehicle.ResetMotionState();
            }
            if (adapter != null)
            {
                adapter.StopWheels();
                // 実測サンプルもリセット後の車体状態で取り直し、古い姿勢の値を残さない
                adapter.CaptureFeedback(Time.fixedTimeAsDouble);
            }
            if (pico != null) pico.ResetCore();
            yield return new WaitForFixedUpdate();
        }

        void ResolveReferences()
        {
            if (vehicle == null)
            {
                vehicle = GetComponent<DiffDriveVehicle>();
                if (vehicle == null) vehicle = GetComponentInParent<DiffDriveVehicle>();
            }
            if (pico == null)
            {
                pico = GetComponent<VirtualPicoBehaviour>();
                if (pico == null) pico = GetComponentInParent<VirtualPicoBehaviour>();
            }
            if (adapter == null)
            {
                adapter = GetComponent<DiffDriveVehicleAdapter>();
                if (adapter == null) adapter = GetComponentInParent<DiffDriveVehicleAdapter>();
            }
        }
    }
}
