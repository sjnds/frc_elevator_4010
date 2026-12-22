package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.tanque.TankConfig;
import frc.robot.subsystems.tanque.TankMotor;
import org.junit.jupiter.api.Test;

class RobotContainerTest {

  @Test
  void elevadorYTanqueNoCompartenCanIds() {
    assertDoesNotThrow(() -> RobotContainer.checkCanIds(ElevatorConfig.REAL, TankConfig.REAL, 7));
  }

  @Test
  void idCompartidoTruena() {
    TankConfig choca =
        new TankConfig(
            new TankMotor("a", 1, false),
            new TankMotor("b", 2, false),
            new TankMotor("c", 3, false),
            new TankMotor("d", 5, false), // 5 = elevador
            true, 40, 8, 0.7, 0.05);
    assertThrows(
        IllegalStateException.class, () -> RobotContainer.checkCanIds(ElevatorConfig.REAL, choca, 7));
  }

  @Test
  void intakeConIdRepetidoTruena() {
    assertThrows(
        IllegalStateException.class,
        () -> RobotContainer.checkCanIds(ElevatorConfig.REAL, TankConfig.REAL, 5));
  }
}
