package frc.robot;

import edu.wpi.first.wpilibj.PS5Controller;

public final class DriverInput {
  private static final PS5Controller driver = new PS5Controller(Constants.Joystick.DriverControllerPort);

  private DriverInput() {}

  public static boolean wantedHubAutoShoot() {
    return driver.getCrossButton();
  }

  public static boolean wantedBothSidePassing() {
    return driver.getTriangleButton();
  }

  public static boolean wantedIntakeReverse() {
    return driver.getSquareButton();
  }

  public static boolean wantedIntakeStop() {
    return driver.getCircleButton();
  }

  public static boolean wantedPivotExtend() {
    return driver.getL1Button();
  }

  public static boolean wantedPivotRetract() {
    return driver.getR1Button();
  }

  public static boolean wantedPivotJiggle() {
    return driver.getOptionsButton();
  }

  public static boolean wantedEvade() {
    return driver.getL2Button();
  }

  public static float driveForward() {
    return deadband((float) -driver.getLeftY());
  }

  public static float driveLeft() {
    return deadband((float) -driver.getLeftX());
  }

  public static float driveOmega() {
    return deadband((float) -driver.getRightX());
  }

  private static float deadband(float value) {
    if (java.lang.Math.abs(value) < Constants.Joystick.Deadband) {
      return 0.0f;
    }

    return value;
  }
}
