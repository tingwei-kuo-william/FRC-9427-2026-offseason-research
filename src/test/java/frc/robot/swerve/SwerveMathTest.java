package frc.robot.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import frc.robot.math.SwerveMath;
import org.joml.Vector2f;
import org.junit.jupiter.api.Test;

class SwerveMathTest {
  private static final float Epsilon = 0.0001f;

  @Test
  void fieldToRobotRotatesByNegativeHeading() {
    Vector2f out = new Vector2f();

    SwerveMath.fieldToRobot(1.0f, 0.0f, SwerveMath.HalfPi, out);

    assertEquals(0.0f, out.x, Epsilon);
    assertEquals(-1.0f, out.y, Epsilon);
  }

  @Test
  void signSquareKeepsSignAndSquaresMagnitude() {
    assertEquals(0.25f, SwerveMath.signSquare(0.5f), Epsilon);
    assertEquals(-0.25f, SwerveMath.signSquare(-0.5f), Epsilon);
  }

  @Test
  void normalCompensationCanBeDisabled() {
    Vector2f velocity = new Vector2f(2.0f, 1.0f);
    Vector2f out = new Vector2f();

    SwerveMath.applyNormalCompensation(velocity, 1.0f, 2.0f, 0.0f, out);

    assertEquals(velocity.x, out.x, Epsilon);
    assertEquals(velocity.y, out.y, Epsilon);
  }

  @Test
  void normalCompensationKeepsTranslationMagnitude() {
    Vector2f velocity = new Vector2f(2.0f, 0.0f);
    Vector2f out = new Vector2f();

    SwerveMath.applyNormalCompensation(velocity, 1.0f, 2.0f, 0.5f, out);

    assertEquals(velocity.length(), out.length(), Epsilon);
    assertTrue(out.y < 0.0f);
  }

  @Test
  void headingHoldUsesWrappedError() {
    float omega =
        SwerveMath.headingHoldOmega(
            -SwerveMath.Pi + 0.1f, SwerveMath.Pi - 0.1f, 1.0f, 2.0f);

    assertEquals(0.2f, omega, Epsilon);
  }

  @Test
  void moduleTargetAddsTranslationAndRotation() {
    Vector2f[] positions = {new Vector2f(1.0f, 1.0f)};
    Vector2f center = new Vector2f();
    float[] speeds = new float[1];
    float[] angles = new float[1];

    SwerveMath.calculateModuleTargets(1.0f, 0.0f, 1.0f, center, positions, speeds, angles);

    assertEquals(1.0f, speeds[0], Epsilon);
    assertEquals(SwerveMath.HalfPi, angles[0], Epsilon);
  }

  @Test
  void desaturateScalesAllSpeedsTogether() {
    float[] speeds = {2.0f, 4.0f};

    float scale = SwerveMath.desaturate(speeds, 2.0f);

    assertEquals(0.5f, scale, Epsilon);
    assertEquals(1.0f, speeds[0], Epsilon);
    assertEquals(2.0f, speeds[1], Epsilon);
  }

  @Test
  void limitVelocityClampsAccelerationMagnitude() {
    Vector2f wanted = new Vector2f(100.0f, 0.0f);
    Vector2f current = new Vector2f();
    Vector2f acceleration = new Vector2f();

    SwerveMath.limitVelocity(
        wanted,
        current,
        0.02f,
        Constants.Swerve.MaxDriveVelocityMps,
        Constants.Swerve.MaxForwardAccelMps2,
        Constants.Swerve.MaxFrontAccelMps2,
        Constants.Swerve.MaxSideAccelMps2,
        1.0f,
        acceleration);

    assertEquals(0.02f, current.length(), Epsilon);
  }

  @Test
  void nearestModuleFindsClosestCorner() {
    Vector2f[] positions = {
      new Vector2f(1.0f, 1.0f),
      new Vector2f(1.0f, -1.0f),
      new Vector2f(-1.0f, 1.0f),
      new Vector2f(-1.0f, -1.0f)
    };

    assertEquals(0, SwerveMath.nearestModule(positions, 0.8f, 0.9f));
    assertEquals(3, SwerveMath.nearestModule(positions, -0.8f, -0.9f));
  }

  @Test
  void moduleReversesForShorterSteerPath() {
    SwerveModule module = new SwerveModule(1, 2, 3, 0.0f);

    module.setMeasuredState(0.0f, 0.0f);
    module.setTarget(SwerveMath.Pi * 0.75f, 2.0f);

    assertEquals(-SwerveMath.Pi * 0.25f, module.getTargetAngleRad(), Epsilon);
    assertTrue(module.getTargetSpeedMps() < 0.0f);
  }

  @Test
  void moduleCosineScalesWhileSteering() {
    SwerveModule module = new SwerveModule(1, 2, 3, 0.0f);

    module.setMeasuredState(0.0f, 0.0f);
    module.setTarget(SwerveMath.Pi / 3.0f, 2.0f);

    assertEquals(1.0f, module.getTargetSpeedMps(), Epsilon);
  }

  @Test
  void arcDisplacementUsesHeadingChange() {
    Vector2f displacement = new Vector2f();

    SwerveMath.arcDisplacement(0.0f, SwerveMath.HalfPi, SwerveMath.HalfPi, displacement);

    assertEquals(1.0f, displacement.x, Epsilon);
    assertEquals(1.0f, displacement.y, Epsilon);
  }

  @Test
  void odometryAveragesModuleDisplacements() {
    Swerve swerve = new Swerve(false);

    swerve.resetPose(0.0f, 0.0f, 0.0f);

    for (int i = 0; i < 4; i++) {
      swerve.getModule(i).setOdometryPosition(1.0f, 0.0f);
    }

    swerve.update();

    assertEquals(1.0f, swerve.getPoseX(), Epsilon);
    assertEquals(0.0f, swerve.getPoseY(), Epsilon);
  }

  @Test
  void odometryRotatesRobotDisplacementToField() {
    Swerve swerve = new Swerve(false);

    swerve.resetPose(0.0f, 0.0f, SwerveMath.HalfPi);

    for (int i = 0; i < 4; i++) {
      swerve.getModule(i).setOdometryPosition(1.0f, 0.0f);
    }

    swerve.update();

    assertEquals(0.0f, swerve.getPoseX(), Epsilon);
    assertEquals(1.0f, swerve.getPoseY(), Epsilon);
  }

  @Test
  void odometryUsesArcDisplacementInsideGeometryRefit() {
    Swerve swerve = new Swerve(false);

    swerve.resetPose(0.0f, 0.0f, 0.0f);

    for (int i = 0; i < 4; i++) {
      swerve.getModule(i).setOdometryPosition(SwerveMath.HalfPi, SwerveMath.HalfPi);
    }

    swerve.update();

    assertEquals(1.0f, swerve.getPoseX(), Epsilon);
    assertEquals(1.0f, swerve.getPoseY(), Epsilon);
  }

  @Test
  void odometryRefitsModuleGeometry() {
    Swerve swerve = new Swerve(false);

    swerve.resetPose(1.0f, 2.0f, SwerveMath.HalfPi);

    assertEquals(
        1.0f - Constants.Swerve.HalfTrackWidthM, swerve.getModuleFieldX(0), Epsilon);
    assertEquals(
        2.0f + Constants.Swerve.HalfWheelBaseM, swerve.getModuleFieldY(0), Epsilon);
  }

  @Test
  void swerveEvadeChoosesFrontLeftForFrontLeftImpact() {
    Swerve swerve = new Swerve(false);

    swerve.reset();
    swerve.setFieldVelocity(1.0f, 1.0f, 0.0f, true);
    swerve.operate();

    assertEquals(0, swerve.getEvadeModuleIndex());
    assertEquals(Constants.Swerve.HalfWheelBaseM, swerve.getCenterOfRotationX(), Epsilon);
    assertEquals(Constants.Swerve.HalfTrackWidthM, swerve.getCenterOfRotationY(), Epsilon);
  }

  @Test
  void limitedVelocityRotatesWithHeadingForConstantFieldCommand() {
    Swerve swerve = new Swerve(false);

    swerve.reset();
    swerve.setFieldVelocity(2.0f, 0.0f, 0.0f, false);

    for (int i = 0; i < 200; i++) {
      swerve.operate();
    }

    assertEquals(2.0f, swerve.getLimitedForwardMps(), 0.01f);
    assertEquals(0.0f, swerve.getLimitedLeftMps(), 0.01f);

    swerve.setHeadingRad(SwerveMath.HalfPi);
    swerve.operate();

    assertEquals(0.0f, swerve.getLimitedForwardMps(), 0.05f);
    assertEquals(-2.0f, swerve.getLimitedLeftMps(), 0.05f);
  }
}
