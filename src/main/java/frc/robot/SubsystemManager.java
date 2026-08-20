package frc.robot;

import frc.robot.math.SwerveMath;
import frc.robot.swerve.Swerve;

public final class SubsystemManager {
  private final Swerve swerve;
  private final RobotSubsystem[] subsystems;
  private float intakeWheelPercent;
  private PivotTarget intakePivotTarget = PivotTarget.RETRACT;
  private float shooterFlywheelRps;

  public SubsystemManager() {
    swerve = new Swerve();
    subsystems = new RobotSubsystem[] {swerve};
  }

  public SubsystemManager(RobotSubsystem... subsystems) {
    swerve = null;
    this.subsystems = subsystems;
  }

  public void reset() {
    for (int i = 0; i < subsystems.length; i++) {
      subsystems[i].reset();
    }
  }

  public void update() {
    for (int i = 0; i < subsystems.length; i++) {
      subsystems[i].update();
    }
  }

  public void operate(RobotState robotState) {
    setTargets(robotState);

    for (int i = 0; i < subsystems.length; i++) {
      subsystems[i].operate();
    }
  }

  void setTargets(RobotState robotState) {
    if (robotState == RobotState.DISABLED) {
      intakeWheelPercent = Constants.Intake.WheelStopPercent;
      intakePivotTarget = PivotTarget.RETRACT;
      shooterFlywheelRps = Constants.Shooter.StopRps;

      if (swerve != null) {
        swerve.stop();
      }

      return;
    }

    boolean wantedHubAutoShoot = DriverInput.wantedHubAutoShoot();
    boolean wantedBothSidePassing = DriverInput.wantedBothSidePassing();
    boolean wantedIntakeStop = DriverInput.wantedIntakeStop();
    boolean wantedIntakeReverse = DriverInput.wantedIntakeReverse();
    boolean wantedPivotJiggle = DriverInput.wantedPivotJiggle();
    boolean wantedPivotRetract = DriverInput.wantedPivotRetract();
    boolean wantedPivotExtend = DriverInput.wantedPivotExtend();

    intakeWheelPercent = getIntakeWheelPercent(wantedIntakeStop, wantedIntakeReverse);
    intakePivotTarget =
        getPivotTarget(wantedPivotJiggle, wantedPivotRetract, wantedPivotExtend);
    shooterFlywheelRps =
        getShooterFlywheelRps(robotState, wantedHubAutoShoot, wantedBothSidePassing);

    if (swerve != null) {
      swerve.setFieldVelocity(
          SwerveMath.signSquare(DriverInput.driveForward()) * Constants.Swerve.MaxDriveVelocityMps,
          SwerveMath.signSquare(DriverInput.driveLeft()) * Constants.Swerve.MaxDriveVelocityMps,
          SwerveMath.signSquare(DriverInput.driveOmega())
              * Constants.Swerve.MaxTeleopAngularVelocityRadPerSec,
          DriverInput.wantedEvade());
    }
  }

  static float getIntakeWheelPercent(boolean wantedStop, boolean wantedReverse) {
    if (wantedStop) {
      return Constants.Intake.WheelStopPercent;
    }

    if (wantedReverse) {
      return Constants.Intake.WheelReversePercent;
    }

    return Constants.Intake.WheelForwardPercent;
  }

  static PivotTarget getPivotTarget(
      boolean wantedJiggle, boolean wantedRetract, boolean wantedExtend) {
    if (wantedJiggle) {
      return PivotTarget.JIGGLE;
    }

    if (wantedRetract) {
      return PivotTarget.RETRACT;
    }

    if (wantedExtend) {
      return PivotTarget.EXTEND;
    }

    return PivotTarget.RETRACT;
  }

  static float getShooterFlywheelRps(
      RobotState robotState, boolean wantedHubAutoShoot, boolean wantedBothSidePassing) {
    if (robotState == RobotState.HUB_AUTO_SHOOT || wantedHubAutoShoot) {
      return Constants.Shooter.HubAutoShootRps;
    }

    if (robotState == RobotState.BOTH_SIDE_PASSING || wantedBothSidePassing) {
      return Constants.Shooter.BothSidePassingRps;
    }

    return Constants.Shooter.StopRps;
  }

  public float getIntakeWheelPercent() {
    return intakeWheelPercent;
  }

  public PivotTarget getIntakePivotTarget() {
    return intakePivotTarget;
  }

  public float getShooterFlywheelRps() {
    return shooterFlywheelRps;
  }

  public Swerve getSwerve() {
    return swerve;
  }

  public enum PivotTarget {
    EXTEND,
    RETRACT,
    JIGGLE
  }
}
