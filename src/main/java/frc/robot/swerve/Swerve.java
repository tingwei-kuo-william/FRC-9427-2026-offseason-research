package frc.robot.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants;
import frc.robot.RobotSubsystem;
import frc.robot.math.SwerveMath;
import org.joml.Math;
import org.joml.Vector2f;

public final class Swerve extends RobotSubsystem {
  private final Vector2f[] modulePositions = {
    new Vector2f(Constants.Swerve.HalfWheelBaseM, Constants.Swerve.HalfTrackWidthM),
    new Vector2f(Constants.Swerve.HalfWheelBaseM, -Constants.Swerve.HalfTrackWidthM),
    new Vector2f(-Constants.Swerve.HalfWheelBaseM, Constants.Swerve.HalfTrackWidthM),
    new Vector2f(-Constants.Swerve.HalfWheelBaseM, -Constants.Swerve.HalfTrackWidthM)
  };
  private final SwerveModule[] modules;
  private final Vector2f wantedFieldVelocity = new Vector2f();
  private final Vector2f wantedRobotVelocity = new Vector2f();
  private final Vector2f compensatedRobotVelocity = new Vector2f();
  private final Vector2f limitedRobotVelocity = new Vector2f();
  private final Vector2f acceleration = new Vector2f();
  private final Vector2f centerOfRotation = new Vector2f();
  private final Vector2f fieldDisplacement = new Vector2f();
  private final Vector2f fieldOffset = new Vector2f();
  private final Vector2f[] moduleDisplacements = {
    new Vector2f(), new Vector2f(), new Vector2f(), new Vector2f()
  };
  private final Vector2f[] moduleFieldPositions = {
    new Vector2f(), new Vector2f(), new Vector2f(), new Vector2f()
  };
  private final float[] moduleSpeeds = new float[4];
  private final float[] moduleAngles = new float[4];
  private final boolean hardwareEnabled;
  private final Pigeon2 pigeon;
  private final StatusSignal<Angle> yawSignal;
  private final BaseStatusSignal[] signals;

  private float headingRad;
  private float previousHeadingRad;
  private float poseX;
  private float poseY;
  private float poseHeadingRad;
  private float requestedOmegaRadPerSec;
  private float omegaRadPerSec;
  private float headingHoldTargetRad;
  private float headingHoldWaitSec;
  private boolean evadeWanted;
  private boolean evading;
  private boolean stopped = true;
  private int evadeModuleIndex;

  public Swerve() {
    this(RobotBase.isReal());
  }

  Swerve(boolean hardwareEnabled) {
    this.hardwareEnabled = hardwareEnabled;
    modules = createModules(hardwareEnabled);

    if (hardwareEnabled) {
      pigeon = new Pigeon2(Constants.Swerve.PigeonId);
      yawSignal = pigeon.getYaw(false);
      configurePigeon();
      signals = createSignals();
      optimizeBusUtilization();
    } else {
      pigeon = null;
      yawSignal = null;
      signals = new BaseStatusSignal[0];
    }
  }

  @Override
  public void reset() {
    wantedFieldVelocity.zero();
    wantedRobotVelocity.zero();
    compensatedRobotVelocity.zero();
    limitedRobotVelocity.zero();
    acceleration.zero();
    centerOfRotation.zero();
    fieldDisplacement.zero();
    fieldOffset.zero();
    headingRad = 0.0f;
    previousHeadingRad = 0.0f;
    poseX = 0.0f;
    poseY = 0.0f;
    poseHeadingRad = 0.0f;
    requestedOmegaRadPerSec = 0.0f;
    omegaRadPerSec = 0.0f;
    headingHoldTargetRad = 0.0f;
    headingHoldWaitSec = 0.0f;
    evadeWanted = false;
    evading = false;
    stopped = true;
    evadeModuleIndex = 0;

    for (int i = 0; i < modules.length; i++) {
      modules[i].reset();
      moduleDisplacements[i].zero();
      moduleFieldPositions[i].zero();
      moduleSpeeds[i] = 0.0f;
      moduleAngles[i] = 0.0f;
    }

    refitModuleFieldPositions();

    if (hardwareEnabled) {
      pigeon.setYaw(0.0);
    }
  }

  @Override
  public void update() {
    if (hardwareEnabled) {
      BaseStatusSignal.refreshAll(signals);
      updateHeadingFromSignal();

      for (int i = 0; i < modules.length; i++) {
        modules[i].updateFromSignals();
      }
    } else {
      for (int i = 0; i < modules.length; i++) {
        modules[i].update();
      }
    }

    updateOdometry();
  }

  @Override
  public void operate() {
    if (stopped) {
      previousHeadingRad = headingRad;
      holdModules();
      return;
    }

    omegaRadPerSec = calculateOmegaRadPerSec();
    SwerveMath.fieldToRobot(
        wantedFieldVelocity.x, wantedFieldVelocity.y, headingRad, wantedRobotVelocity);
    SwerveMath.applyNormalCompensation(
        wantedRobotVelocity,
        omegaRadPerSec,
        Constants.Swerve.MaxTeleopAngularVelocityRadPerSec,
        Constants.Swerve.NormalCompensationK,
        compensatedRobotVelocity);
    alignLimitedVelocityToHeading();
    SwerveMath.limitVelocity(
        compensatedRobotVelocity,
        limitedRobotVelocity,
        Constants.CycleTimeSec,
        Constants.Swerve.MaxDriveVelocityMps,
        Constants.Swerve.MaxForwardAccelMps2,
        Constants.Swerve.MaxFrontAccelMps2,
        Constants.Swerve.MaxSideAccelMps2,
        Constants.Swerve.MaxSkidAccelMps2,
        acceleration);

    if (limitedRobotVelocity.lengthSquared() < 0.000001f && Math.abs(omegaRadPerSec) < 0.0001f) {
      holdModules();
      return;
    }

    updateCenterOfRotation();
    SwerveMath.calculateModuleTargets(
        limitedRobotVelocity.x,
        limitedRobotVelocity.y,
        omegaRadPerSec,
        centerOfRotation,
        modulePositions,
        moduleSpeeds,
        moduleAngles);
    SwerveMath.desaturate(moduleSpeeds, Constants.Swerve.MaxDriveVelocityMps);

    for (int i = 0; i < modules.length; i++) {
      if (Math.abs(moduleSpeeds[i]) < Constants.Swerve.ModuleHoldSpeedMps) {
        modules[i].setTarget(modules[i].getTargetAngleRad(), 0.0f);
      } else {
        modules[i].setTarget(moduleAngles[i], moduleSpeeds[i]);
      }

      modules[i].operate();
    }
  }

  public void setFieldVelocity(
      float forwardMps, float leftMps, float omegaRadPerSec, boolean evadeWanted) {
    wantedFieldVelocity.set(forwardMps, leftMps);
    requestedOmegaRadPerSec = omegaRadPerSec;
    this.evadeWanted = evadeWanted;
    stopped = false;
  }

  public void setHeadingRad(float headingRad) {
    this.headingRad = SwerveMath.wrapRad(headingRad);
    poseHeadingRad = this.headingRad;
    headingHoldTargetRad = this.headingRad;
    refitModuleFieldPositions();
  }

  public void resetPose(float x, float y, float headingRad) {
    poseX = x;
    poseY = y;
    this.headingRad = SwerveMath.wrapRad(headingRad);
    poseHeadingRad = this.headingRad;
    previousHeadingRad = this.headingRad;
    limitedRobotVelocity.zero();
    headingHoldTargetRad = this.headingRad;
    headingHoldWaitSec = 0.0f;

    for (int i = 0; i < modules.length; i++) {
      modules[i].resetOdometry();
    }

    refitModuleFieldPositions();

    if (hardwareEnabled) {
      pigeon.setYaw(radiansToDegrees(this.headingRad));
    }
  }

  public void stop() {
    wantedFieldVelocity.zero();
    wantedRobotVelocity.zero();
    compensatedRobotVelocity.zero();
    limitedRobotVelocity.zero();
    previousHeadingRad = headingRad;
    requestedOmegaRadPerSec = 0.0f;
    omegaRadPerSec = 0.0f;
    headingHoldTargetRad = headingRad;
    headingHoldWaitSec = 0.0f;
    evadeWanted = false;
    evading = false;
    stopped = true;
    centerOfRotation.zero();

    for (int i = 0; i < modules.length; i++) {
      modules[i].stop();
    }
  }

  public SwerveModule getModule(int index) {
    return modules[index];
  }

  public float getCenterOfRotationX() {
    return centerOfRotation.x;
  }

  public float getCenterOfRotationY() {
    return centerOfRotation.y;
  }

  public float getLimitedForwardMps() {
    return limitedRobotVelocity.x;
  }

  public float getLimitedLeftMps() {
    return limitedRobotVelocity.y;
  }

  public float getPoseX() {
    return poseX;
  }

  public float getPoseY() {
    return poseY;
  }

  public float getPoseHeadingRad() {
    return poseHeadingRad;
  }

  public float getModuleFieldX(int index) {
    return moduleFieldPositions[index].x;
  }

  public float getModuleFieldY(int index) {
    return moduleFieldPositions[index].y;
  }

  public int getEvadeModuleIndex() {
    return evadeModuleIndex;
  }

  private void updateHeadingFromSignal() {
    headingRad =
        degreesToRadians((float) yawSignal.getValueAsDouble() * Constants.Swerve.PigeonGyroScalarZ);
  }

  private void updateOdometry() {
    float centerX = 0.0f;
    float centerY = 0.0f;

    for (int i = 0; i < modules.length; i++) {
      modules[i].getArcDisplacement(moduleDisplacements[i]);
      SwerveMath.robotToField(
          moduleDisplacements[i].x, moduleDisplacements[i].y, headingRad, fieldDisplacement);
      moduleFieldPositions[i].add(fieldDisplacement);
      SwerveMath.robotToField(
          modulePositions[i].x, modulePositions[i].y, headingRad, fieldOffset);
      centerX += moduleFieldPositions[i].x - fieldOffset.x;
      centerY += moduleFieldPositions[i].y - fieldOffset.y;
    }

    poseX = centerX / modules.length;
    poseY = centerY / modules.length;
    poseHeadingRad = headingRad;
    refitModuleFieldPositions();
  }

  private void refitModuleFieldPositions() {
    for (int i = 0; i < modules.length; i++) {
      SwerveMath.robotToField(
          modulePositions[i].x, modulePositions[i].y, headingRad, fieldOffset);
      moduleFieldPositions[i].set(poseX + fieldOffset.x, poseY + fieldOffset.y);
    }
  }

  private void holdModules() {
    for (int i = 0; i < modules.length; i++) {
      modules[i].stop();
      modules[i].operate();
    }
  }

  private void updateCenterOfRotation() {
    if (!evadeWanted) {
      evading = false;
      centerOfRotation.zero();
      return;
    }

    if (!evading) {
      chooseEvadeModule();
      evading = true;
    }

    centerOfRotation.set(modulePositions[evadeModuleIndex]);
  }

  private float calculateOmegaRadPerSec() {
    if (Math.abs(requestedOmegaRadPerSec) > Constants.Swerve.HeadingHoldOmegaDeadband) {
      headingHoldTargetRad = headingRad;
      headingHoldWaitSec = 0.0f;
      return requestedOmegaRadPerSec;
    }

    if (wantedFieldVelocity.lengthSquared() < 0.000001f) {
      headingHoldTargetRad = headingRad;
      headingHoldWaitSec = 0.0f;
      return 0.0f;
    }

    if (headingHoldWaitSec < Constants.Swerve.HeadingHoldDelaySec) {
      headingHoldTargetRad = headingRad;
      headingHoldWaitSec += Constants.CycleTimeSec;
      return 0.0f;
    }

    return SwerveMath.headingHoldOmega(
        headingHoldTargetRad,
        headingRad,
        Constants.Swerve.HeadingHoldP,
        Constants.Swerve.MaxTeleopAngularVelocityRadPerSec);
  }

  private void chooseEvadeModule() {
    float speedSquared = limitedRobotVelocity.lengthSquared();
    float impactX = Constants.Swerve.RobotRadiusM;
    float impactY = 0.0f;

    if (speedSquared > 0.0001f) {
      float scale = Constants.Swerve.RobotRadiusM / Math.sqrt(speedSquared);
      impactX = limitedRobotVelocity.x * scale;
      impactY = limitedRobotVelocity.y * scale;
    }

    evadeModuleIndex = SwerveMath.nearestModule(modulePositions, impactX, impactY);
  }

  private void configurePigeon() {
    Pigeon2Configuration config = new Pigeon2Configuration();
    config.MountPose.MountPoseYaw = Constants.Swerve.PigeonMountPoseYawDeg;
    config.MountPose.MountPosePitch = Constants.Swerve.PigeonMountPosePitchDeg;
    config.MountPose.MountPoseRoll = Constants.Swerve.PigeonMountPoseRollDeg;
    pigeon.getConfigurator().apply(config);
    BaseStatusSignal.setUpdateFrequencyForAll(Constants.Swerve.StatusSignalHz, yawSignal);
  }

  private void alignLimitedVelocityToHeading() {
    float deltaHeading = SwerveMath.wrapRad(headingRad - previousHeadingRad);
    SwerveMath.fieldToRobot(
        limitedRobotVelocity.x, limitedRobotVelocity.y, deltaHeading, limitedRobotVelocity);
    previousHeadingRad = headingRad;
  }

  private void optimizeBusUtilization() {
    pigeon.optimizeBusUtilization(Constants.Swerve.UnusedSignalHz);

    for (int i = 0; i < modules.length; i++) {
      modules[i].optimizeBusUtilization();
    }
  }

  private BaseStatusSignal[] createSignals() {
    BaseStatusSignal[] createdSignals =
        new BaseStatusSignal[1 + modules.length * SwerveModule.SignalCount];
    createdSignals[0] = yawSignal;

    for (int i = 0; i < modules.length; i++) {
      modules[i].addSignals(createdSignals, 1 + i * SwerveModule.SignalCount);
    }

    return createdSignals;
  }

  private static SwerveModule[] createModules(boolean hardwareEnabled) {
    return new SwerveModule[] {
      new SwerveModule(
          Constants.Swerve.FrontLeftDriveId,
          Constants.Swerve.FrontLeftSteerId,
          Constants.Swerve.FrontLeftEncoderId,
          Constants.Swerve.FrontLeftMagnetOffset,
          Constants.Swerve.FrontLeftDriveInverted,
          hardwareEnabled),
      new SwerveModule(
          Constants.Swerve.FrontRightDriveId,
          Constants.Swerve.FrontRightSteerId,
          Constants.Swerve.FrontRightEncoderId,
          Constants.Swerve.FrontRightMagnetOffset,
          Constants.Swerve.FrontRightDriveInverted,
          hardwareEnabled),
      new SwerveModule(
          Constants.Swerve.BackLeftDriveId,
          Constants.Swerve.BackLeftSteerId,
          Constants.Swerve.BackLeftEncoderId,
          Constants.Swerve.BackLeftMagnetOffset,
          Constants.Swerve.BackLeftDriveInverted,
          hardwareEnabled),
      new SwerveModule(
          Constants.Swerve.BackRightDriveId,
          Constants.Swerve.BackRightSteerId,
          Constants.Swerve.BackRightEncoderId,
          Constants.Swerve.BackRightMagnetOffset,
          Constants.Swerve.BackRightDriveInverted,
          hardwareEnabled)
    };
  }

  private static float degreesToRadians(float degrees) {
    return degrees * SwerveMath.Pi / 180.0f;
  }

  private static double radiansToDegrees(float radians) {
    return radians * 180.0 / SwerveMath.Pi;
  }
}
