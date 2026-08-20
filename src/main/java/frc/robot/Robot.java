package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.livewindow.LiveWindow;

public final class Robot extends TimedRobot {
  private final SubsystemManager subsystemManager = new SubsystemManager();

  private RobotState robotState = RobotState.TRAVEL;

  public Robot() {
    super(Constants.CycleTimeSec);
  }

  private RobotState getRobotState() {
    if (DriverStation.isDisabled()) {
      return RobotState.DISABLED;
    }

    if (DriverStation.isAutonomous()) {
      return RobotState.TRAVEL;
    }

    if (DriverInput.wantedHubAutoShoot()) {
      return RobotState.HUB_AUTO_SHOOT;
    }

    if (DriverInput.wantedBothSidePassing()) {
      return RobotState.BOTH_SIDE_PASSING;
    }

    return RobotState.TRAVEL;
  }

  @Override
  public void robotInit() {
    LiveWindow.disableAllTelemetry();
    subsystemManager.reset();
    System.gc();
  }

  @Override
  public void robotPeriodic() {
    robotState = getRobotState();
    subsystemManager.update();
    subsystemManager.operate(robotState);
  }

  @Override
  public void autonomousInit() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    robotState = RobotState.TRAVEL;
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void disabledInit() {
    robotState = RobotState.DISABLED;
    System.gc();
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void testInit() {}

  @Override
  public void testPeriodic() {}
}
