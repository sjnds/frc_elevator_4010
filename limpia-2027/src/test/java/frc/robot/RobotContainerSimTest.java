package frc.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;

import frc.lib.SimHarness;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** El robot completo arranca en simulación con los mecanismos de la librería. */
class RobotContainerSimTest {
  @BeforeEach
  void setUp() {
    SimHarness.setUp();
  }

  @AfterEach
  void tearDown() {
    SimHarness.tearDown();
  }

  @Test
  void arrancaYCorreUnSegundo() {
    assertDoesNotThrow(
        () -> {
          new RobotContainer();
          SimHarness.runFor(1.0);
        });
  }
}
