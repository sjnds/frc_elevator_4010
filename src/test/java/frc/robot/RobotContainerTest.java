package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.tanque.TankConfig;
import org.junit.jupiter.api.Test;

class RobotContainerTest {

  @Test
  void elevadorYTanqueNoCompartenCanIds() {
    assertDoesNotThrow(() -> RobotContainer.checkCanIds(ElevatorConfig.REAL, TankConfig.REAL));
  }

  @Test
  void idCompartidoTruena() {
    TankConfig choca = new TankConfig(1, 2, 3, 5, true, false, true, true, 40, 8, 0.7, 0.08);
    assertThrows(
        IllegalStateException.class, () -> RobotContainer.checkCanIds(ElevatorConfig.REAL, choca));
  }
}
