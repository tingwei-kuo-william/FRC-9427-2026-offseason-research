package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class SubsystemManagerTest {
  @Test
  void intakeStopBeatsReverseAndForward() {
    assertEquals(Constants.Intake.WheelStopPercent, SubsystemManager.getIntakeWheelPercent(true, true));
  }

  @Test
  void intakeReverseBeatsForward() {
    assertEquals(Constants.Intake.WheelReversePercent, SubsystemManager.getIntakeWheelPercent(false, true));
  }

  @Test
  void intakeDefaultsForward() {
    assertEquals(Constants.Intake.WheelForwardPercent, SubsystemManager.getIntakeWheelPercent(false, false));
  }

  @Test
  void pivotJiggleBeatsRetractAndExtend() {
    assertEquals(
        SubsystemManager.PivotTarget.JIGGLE, SubsystemManager.getPivotTarget(true, true, true));
  }

  @Test
  void pivotRetractBeatsExtend() {
    assertEquals(
        SubsystemManager.PivotTarget.RETRACT, SubsystemManager.getPivotTarget(false, true, true));
  }

  @Test
  void pivotDefaultsRetracted() {
    assertEquals(
        SubsystemManager.PivotTarget.RETRACT, SubsystemManager.getPivotTarget(false, false, false));
  }

  @Test
  void hubAutoShootTargetBeatsPassing() {
    assertEquals(
        Constants.Shooter.HubAutoShootRps,
        SubsystemManager.getShooterFlywheelRps(RobotState.HUB_AUTO_SHOOT, true, true));
  }

  @Test
  void passingTargetUsedWithoutShoot() {
    assertEquals(
        Constants.Shooter.BothSidePassingRps,
        SubsystemManager.getShooterFlywheelRps(RobotState.BOTH_SIDE_PASSING, false, true));
  }

  @Test
  void travelStopsShooter() {
    assertEquals(
        Constants.Shooter.StopRps,
        SubsystemManager.getShooterFlywheelRps(RobotState.TRAVEL, false, false));
  }

  @Test
  void disabledSetsSafeTargets() {
    SubsystemManager manager = new SubsystemManager(new ProbeSubsystem());

    manager.setTargets(RobotState.DISABLED);

    assertEquals(Constants.Intake.WheelStopPercent, manager.getIntakeWheelPercent());
    assertEquals(SubsystemManager.PivotTarget.RETRACT, manager.getIntakePivotTarget());
    assertEquals(Constants.Shooter.StopRps, manager.getShooterFlywheelRps());
  }

  @Test
  void managerRunsSubsystemLifecycle() {
    ProbeSubsystem subsystem = new ProbeSubsystem();
    SubsystemManager manager = new SubsystemManager(subsystem);

    manager.reset();
    manager.update();
    manager.operate(RobotState.DISABLED);

    assertEquals(1, subsystem.resetCount);
    assertEquals(1, subsystem.updateCount);
    assertEquals(1, subsystem.operateCount);
  }

  private static final class ProbeSubsystem extends RobotSubsystem {
    private int resetCount;
    private int updateCount;
    private int operateCount;

    @Override
    public void reset() {
      resetCount++;
    }

    @Override
    public void update() {
      updateCount++;
    }

    @Override
    public void operate() {
      operateCount++;
    }
  }
}
