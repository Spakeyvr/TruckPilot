// Mirror of plugin/src/truckpilot_shared.h. Keep in sync; bump LayoutVersion on any change.
using System.Runtime.InteropServices;

namespace TruckPilot.Ipc;

public static class SharedNames
{
    public const string TelemetryMapping = @"Local\TruckPilot.Telemetry.v1";
    public const string ControlMapping = @"Local\TruckPilot.Control.v1";
    public const uint TelemetryMagic = 0x4C545054; // 'TPTL'
    public const uint ControlMagic = 0x54435054;   // 'TPCT'
    public const uint LayoutVersion = 1;
    public const int TelemetrySize = 216;
    public const int ControlSize = 36;
}

[Flags]
public enum TpButtons : uint
{
    None = 0,
    LBlinker = 1u << 0,
    RBlinker = 1u << 1,
    CruiseControl = 1u << 2,
    CruiseInc = 1u << 3,
    CruiseDec = 1u << 4,
    CruiseResume = 1u << 5,
    AccMode = 1u << 6,
    LaneAssist = 1u << 7,
    Hazard = 1u << 8,       // plugins before 2026-12-15 ignore it
}

[StructLayout(LayoutKind.Sequential, Pack = 1)]
public struct TpTelemetry
{
    public uint Magic, LayoutVersion, Sequence, TelemetryGameVersion;
    public ulong FrameCounter, RenderTimeUs, SimulationTimeUs, PausedSimulationTimeUs;
    public byte Paused, InputDeviceActive, ControlLinkOk, Pad0;
    public double PosX, PosY, PosZ;
    public float Heading, Pitch, Roll;      // unit range: 1.0 = 360 deg, counterclockwise
    public float Speed;                     // m/s
    public float LinVelX, LinVelY, LinVelZ; // m/s, vehicle space
    public float AngVelX, AngVelY, AngVelZ; // rotations/s, vehicle space (Y = up/yaw)
    public float LinAccX, LinAccY, LinAccZ;
    public float InputSteering, InputThrottle, InputBrake, InputClutch;
    public float EffectiveSteering, EffectiveThrottle, EffectiveBrake, EffectiveClutch;
    public float CruiseControl, EngineRpm;  // cruise in m/s, 0 = off
    public int Gear, DisplayedGear;
    public byte LBlinker, RBlinker, LightLBlinker, LightRBlinker, HazardWarning, ParkingBrake, MotorBrake, EngineEnabled;
    public float NavigationDistance, NavigationTime, NavigationSpeedLimit, LocalScale;
    public float SentSteering, SentAforward, SentAbackward;
    public uint SentButtons;

    public readonly int GameVersionMajor => (int)(TelemetryGameVersion >> 16);
    public readonly int GameVersionMinor => (int)(TelemetryGameVersion & 0xFFFF);

    // Keep bad samples out of persistent steering, pedal and driver-override filters.
    public readonly bool HasDrivingData => (PosX != 0 || PosZ != 0)
        && float.IsFinite((float)PosX) && float.IsFinite((float)PosY) && float.IsFinite((float)PosZ)
        && float.IsFinite(Heading) && float.IsFinite(Speed) && float.IsFinite(EffectiveSteering)
        && float.IsFinite(InputSteering) && float.IsFinite(InputBrake) && float.IsFinite(InputThrottle)
        && float.IsFinite(SentSteering) && float.IsFinite(SentAforward) && float.IsFinite(SentAbackward)
        && float.IsFinite(NavigationSpeedLimit) && float.IsFinite(CruiseControl);
}

public struct TpControl
{
    public bool Enable;
    public float Steering;  // -1..1, counterclockwise positive (= left), added to the player's wheel
    public float Aforward;  // 0..1 throttle, added to the player's pedal
    public float Abackward; // 0..1 brake, added to the player's pedal
    public TpButtons Buttons;
}
