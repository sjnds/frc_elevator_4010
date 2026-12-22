package frc.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.SimHarness;
import frc.lib.motor.MotorConfig;
import frc.lib.motor.PidGains;
import frc.lib.motor.sim.SimMotorIO;
import frc.lib.motor.sim.SimPlants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.math.system.DCMotor;

class VelocityAndRollerTest {
  @BeforeEach
  void setUp() {
    SimHarness.setUp();
  }

  @AfterEach
  void tearDown() {
    SimHarness.tearDown();
  }

  @Test
  void volanteLlegaAVelocidadYSeDetiene() {
    MotorConfig motor = MotorConfig.single("Vol", 30, false, 40, MotorConfig.angular(1.0)).coast();
    VelocityMechanism v =
        new VelocityMechanism(
            new SimMotorIO(motor, new PidGains(0.05, 0, 0), SimPlants.flywheel(DCMotor.getNeo(1), 1.0, 0.002)),
            new VelocityMechanism.Config("Vol", 0.0, 12.0 / 594.0, VelocityMechanism.rpm(100)));
    Command girar = v.runAt(VelocityMechanism.rpm(3000));
    SimHarness.schedule(girar);
    double t = SimHarness.runUntil(v::isAtSpeed, 3.0);
    assertFalse(Double.isNaN(t), "no llegó a 3000 RPM");
    girar.cancel();
    SimHarness.runFor(0.1);
    assertFalse(v.isAtSpeed());
  }

  private SimPlants.Roller rollerSim;

  private RollerMechanism rodillo() {
    rollerSim = SimPlants.roller(DCMotor.getNeo(1), 3.0, 0.0005);
    return new RollerMechanism(
        new SimMotorIO(MotorConfig.single("Rod", 7, false, 30, MotorConfig.angular(3.0)), PidGains.ZERO, rollerSim),
        new RollerMechanism.Config("Rod", 8.0, -6.0, 1.0, 20.0, 10.0, 0.2));
  }

  @Test
  void rodilloDetectaPiezaPorCorriente() {
    RollerMechanism r = rodillo();
    Command agarrar = r.agarrarHastaTener();
    SimHarness.schedule(agarrar);
    SimHarness.runFor(0.5);
    assertFalse(r.hasPiece(), "girando libre no debe creer que tiene pieza");
    rollerSim.setBlocked(true);
    double t = SimHarness.runUntil(r::hasPiece, 1.0);
    assertFalse(Double.isNaN(t));
    SimHarness.runFor(0.04);
    assertFalse(agarrar.isScheduled(), "agarrarHastaTener debe terminar sola");
    assertEquals(1.0, r.inputs().appliedVolts, 1e-9, "con pieza se queda sosteniendo");
  }

  @Test
  void soltarOlvidaLaPieza() {
    RollerMechanism r = rodillo();
    rollerSim.setBlocked(true);
    SimHarness.schedule(r.agarrarHastaTener());
    SimHarness.runFor(0.5);
    assertTrue(r.hasPiece());
    rollerSim.setBlocked(false);
    SimHarness.schedule(r.soltar().withTimeout(0.3));
    SimHarness.runFor(0.1);
    assertFalse(r.hasPiece());
    assertTrue(r.inputs().appliedVolts < 0, "soltar empuja hacia afuera");
  }

  @Test
  void soltarCuandoEsperaElPermiso() {
    boolean[] listo = {false};
    RollerMechanism r = rodillo();
    rollerSim.setBlocked(true);
    SimHarness.schedule(r.agarrarHastaTener());
    SimHarness.runFor(0.5);
    SimHarness.schedule(r.soltarCuando(() -> listo[0]));
    SimHarness.runFor(0.3);
    assertTrue(r.hasPiece(), "no debe soltar sin permiso");
    assertEquals(1.0, r.inputs().appliedVolts, 1e-9, "mientras espera, sostiene");
    listo[0] = true;
    SimHarness.runFor(0.1);
    listo[0] = false;
    SimHarness.runFor(0.1);
    assertFalse(r.hasPiece());
    assertEquals(-6.0, r.inputs().appliedVolts, 1e-9, "ya empezó a soltar: no se detiene");
  }

  @Test
  void conSensorUsaElSensor() {
    boolean[] sensor = {false};
    RollerMechanism r =
        new RollerMechanism(
            new SimMotorIO(MotorConfig.single("S", 8, false, 30, 1.0), PidGains.ZERO,
                SimPlants.roller(DCMotor.getNeo550(1), 5.0, 0.0002)),
            new RollerMechanism.Config("S", 6.0, -6.0, 0.5, 15.0, 5.0, 0.1),
            () -> sensor[0]);
    SimHarness.runFor(0.1);
    assertFalse(r.hasPiece());
    sensor[0] = true;
    SimHarness.runFor(0.04);
    assertTrue(r.hasPiece());
  }
}
