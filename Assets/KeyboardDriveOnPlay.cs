using System.Collections;
using UnityEngine;
using VehiclePhysics;
using AWSIM.Scripts.Vehicles.VPP_Integration;
using AWSIM.Scripts.Vehicles.VPP_Integration.Enums;

/// <summary>
/// On Play: switch the ego from Autonomous to Manual (keyboard) control and put it in Drive,
/// so you can drive straight away without Autoware or the UI toggle.
/// Keys (VPP standard input): W/S or Up/Down = throttle/brake, A/D or Left/Right = steer,
/// Space = handbrake, Left Shift / Left Ctrl = gear up/down (P-R-N-D), P = park.
/// Set Enabled = false to restore the normal Autoware-controlled start.
/// </summary>
public class KeyboardDriveOnPlay : MonoBehaviour
{
    const bool Enabled = true;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AutoCreate()
    {
        if (!Enabled || FindObjectOfType<KeyboardDriveOnPlay>() != null) return;
        new GameObject("KeyboardDriveOnPlay (auto)").AddComponent<KeyboardDriveOnPlay>();
    }

    IEnumerator Start()
    {
        AutowareVPPAdapter adapter = null;
        for (int i = 0; i < 300 && adapter == null; i++)   // wait up to ~300 frames for the ego to spawn
        {
            adapter = FindObjectOfType<AutowareVPPAdapter>();
            if (adapter == null) yield return null;
        }
        if (adapter == null) { Debug.LogWarning("[KeyboardDriveOnPlay] Ego not found."); yield break; }

        // Let the adapter's Start() run first (it forces Park), then override.
        yield return new WaitForFixedUpdate();
        yield return null;

        adapter.ControlModeInput = VPPControlMode.Manual;
        var controller = adapter.GetComponent<VPVehicleController>();
        if (controller != null)
            controller.data.bus[Channel.Input][InputData.AutomaticGear] = (int)Gearbox.AutomaticGear.D;

        Debug.Log("[KeyboardDriveOnPlay] Manual keyboard control ON, gear D. Drive with W/A/S/D or arrows.");
    }
}
