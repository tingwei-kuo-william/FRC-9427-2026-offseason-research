package frc.robot.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.math.SwerveMath;
import org.junit.jupiter.api.Test;

class SwerveModuleTest {
  private static final float Epsilon = 0.0001f;

  @Test
  void reversesForShorterSteerPath() {
    SwerveModule module = new SwerveModule(1, 2, 3, 0.0f);

    module.setMeasuredState(0.0f, 0.0f);
    module.setTarget(SwerveMath.Pi * 0.75f, 2.0f);

    assertEquals(-SwerveMath.Pi * 0.25f, module.getTargetAngleRad(), Epsilon);
    assertTrue(module.getTargetSpeedMps() < 0.0f);
  }

  @Test
  void cosineScalesWhileSteering() {
    SwerveModule module = new SwerveModule(1, 2, 3, 0.0f);

    module.setMeasuredState(0.0f, 0.0f);
    module.setTarget(SwerveMath.Pi / 3.0f, 2.0f);

    assertEquals(1.0f, module.getTargetSpeedMps(), Epsilon);
  }

  @Test
  void continuousTargetDoesNotJumpAcrossWrap() {
    SwerveModule module = new SwerveModule(1, 2, 3, 0.0f);

    module.setMeasuredState(SwerveMath.Pi - 0.1f, 0.0f);
    module.setTarget(-SwerveMath.Pi + 0.1f, 1.0f);

    assertEquals(SwerveMath.Pi + 0.1f, module.getTargetAngleRad(), Epsilon);
    assertTrue(module.getTargetSpeedMps() > 0.0f);
  }
}
