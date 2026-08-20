package frc.robot;

import com.ctre.phoenix6.signals.InvertedValue;
import org.joml.Math;

public final class Constants {
  private Constants() {}

  public static final float CycleTimeSec = 0.020f;

  public static final class Joystick {
    public static final int DriverControllerPort = 0;
    public static final float Deadband = 0.05f;

    private Joystick() {}
  }

  public static final class Intake {
    public static final float WheelForwardPercent = 1.0f;
    public static final float WheelReversePercent = -1.0f;
    public static final float WheelStopPercent = 0.0f;

    private Intake() {}
  }

  public static final class Shooter {
    public static final float HubAutoShootRps = 80.0f;
    public static final float BothSidePassingRps = 45.0f;
    public static final float StopRps = 0.0f;

    private Shooter() {}
  }

  public static final class Swerve {
    public static final float InchesToMeters = 0.0254f;
    public static final float TrackWidthM = 22.75f * InchesToMeters;
    public static final float WheelBaseM = 20.75f * InchesToMeters;
    public static final float HalfTrackWidthM = TrackWidthM * 0.5f;
    public static final float HalfWheelBaseM = WheelBaseM * 0.5f;
    public static final float WheelRadiusM = 2.0f * InchesToMeters;
    public static final float WheelCircumferenceM = 2.0f * 3.1415927f * WheelRadiusM;
    public static final float RobotRadiusM = 
      Math.sqrt(HalfTrackWidthM * HalfTrackWidthM + HalfWheelBaseM * HalfWheelBaseM);
    public static final float RobotMassKg = 111.5f * 0.453592f;
    public static final float CoefficientOfFriction = 0.90f;
    public static final float MaxFrictionForceN = RobotMassKg * 9.81f * CoefficientOfFriction;
    public static final float MaxDriveAccelMps2 = MaxFrictionForceN / RobotMassKg;
    public static final float AccelerationSafetyFactor = 0.70f;
    public static final float MaxForwardAccelMps2 =
        MaxDriveAccelMps2 * AccelerationSafetyFactor;
    public static final float MaxFrontAccelMps2 = MaxForwardAccelMps2;
    public static final float MaxSideAccelMps2 = MaxForwardAccelMps2;
    public static final float MaxSkidAccelMps2 = MaxForwardAccelMps2;
    public static final float MaxDriveVelocityMps = 4.0f;
    public static final float MaxAutoDriveVelocityMps = 4.0f;
    public static final float MaxAngularVelocityRadPerSec = 10.0f;
    public static final float MaxTeleopAngularVelocityRadPerSec = 2.0f;
    public static final float DriveGearRatio = 4.71f;
    public static final float SteerGearRatio = 287.0f / 11.0f;
    public static final float DrivePositionCoefficient = 1.0f;
    public static final float SignalTimeoutSec = 0.018f;
    public static final double StatusSignalHz = 100.0;
    public static final double AbsoluteSignalHz = 4.0;
    public static final double UnusedSignalHz = 0.0;
    public static final double ControlRequestHz = 0.0;
    public static final float NormalCompensationK = 0.0f;
    public static final float HeadingHoldDelaySec = 0.35f;
    public static final float HeadingHoldP = 4.0f;
    public static final float HeadingHoldOmegaDeadband = 0.0001f;
    public static final float ModuleHoldSpeedMps = 0.02f;
    public static final int FrontLeftDriveId = 6;
    public static final int FrontLeftSteerId = 5;
    public static final int FrontLeftEncoderId = 3;
    public static final int FrontRightDriveId = 2;
    public static final int FrontRightSteerId = 46;
    public static final int FrontRightEncoderId = 1;
    public static final int BackLeftDriveId = 8;
    public static final int BackLeftSteerId = 7;
    public static final int BackLeftEncoderId = 4;
    public static final int BackRightDriveId = 4;
    public static final int BackRightSteerId = 3;
    public static final int BackRightEncoderId = 2;
    public static final int PigeonId = 11;
    public static final float PigeonMountPoseYawDeg = 0.0f;
    public static final float PigeonMountPosePitchDeg = 0.0f;
    public static final float PigeonMountPoseRollDeg = 0.0f;
    public static final float PigeonGyroScalarZ = 1.0f;
    public static final float FrontLeftMagnetOffset = -0.258544921875f;
    public static final float FrontRightMagnetOffset = 0.289794921875f;
    public static final float BackLeftMagnetOffset = 0.30126953125f;
    public static final float BackRightMagnetOffset = 0.19580078125f;
    public static final InvertedValue FrontLeftDriveInverted = InvertedValue.CounterClockwise_Positive;
    public static final InvertedValue FrontRightDriveInverted = InvertedValue.Clockwise_Positive;
    public static final InvertedValue BackLeftDriveInverted = InvertedValue.CounterClockwise_Positive;
    public static final InvertedValue BackRightDriveInverted = InvertedValue.Clockwise_Positive;
    public static final float DriveP = 0.0021f * WheelCircumferenceM;
    public static final float DriveI = 0.0f;
    public static final float DriveD = 0.0f;
    public static final float DriveS = 0.18f;
    public static final float DriveV = 2.35f * WheelCircumferenceM;
    public static final float DriveA = 0.05f * WheelCircumferenceM;
    public static final float SteerP = 11.0f * 2.0f * 3.1415927f;
    public static final float SteerI = 0.0f;
    public static final float SteerD = 0.0f;
    public static final float DriveSupplyCurrentLimitA = 60.0f;
    public static final float DriveStatorCurrentLimitA = 60.0f;
    public static final float SteerSupplyCurrentLimitA = 40.0f;
    public static final float SteerStatorCurrentLimitA = 60.0f;
    public static final float ClosedLoopRampPeriodSec = 0.020f;

    private Swerve() {}
  }
}
