package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import frc.lib.SimHarness;
import frc.lib.motor.sim.SimMotorIO;
import frc.lib.motor.sim.SimPlants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.system.DCMotor;

/** El elevador de ROBOT1, ya sobre la librería, llega a cada altura con nombre en simulación. */
class ElevatorSimTest {
  @BeforeEach
  void setUp() {
    SimHarness.setUp();
  }

  @AfterEach
  void tearDown() {
    SimHarness.tearDown();
  }

  @ParameterizedTest
  @EnumSource(ElevatorHeight.class)
  void llegaACadaAltura(ElevatorHeight altura) {
    ElevatorConfig cfg = ElevatorConfig.SIM;
    Elevator e =
        new Elevator(
            new SimMotorIO(cfg.motorConfig(), cfg.pidGains(),
                SimPlants.elevator(DCMotor.getNeo(2), cfg.gearRatio(), 10.2,
                    cfg.drumDiameterMeters() / 2.0, cfg.minHeightMeters(), cfg.maxHeightMeters(),
                    cfg.minHeightMeters())),
            cfg);
    SimHarness.schedule(e.goTo(altura));
    double t = SimHarness.runUntil(e::isAtGoal, 4.0);
    assertFalse(Double.isNaN(t), "no llegó a " + altura);
    SimHarness.runFor(0.5);
    assertEquals(altura.meters, e.getHeightMeters(), 0.03);
  }
}
