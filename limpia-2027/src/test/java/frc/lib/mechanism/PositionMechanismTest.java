package frc.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.SimHarness;
import frc.lib.motor.MotorConfig;
import frc.lib.motor.MotorIO;
import frc.lib.motor.MotorInputs;
import frc.lib.motor.PidGains;
import frc.lib.motor.sim.SimMotorIO;
import frc.lib.motor.sim.SimPlants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;

class PositionMechanismTest {
  @BeforeEach
  void setUp() {
    SimHarness.setUp();
  }

  @AfterEach
  void tearDown() {
    SimHarness.tearDown();
  }

  /** IO falso que reporta lo que la prueba quiera y guarda el último voltaje pedido. */
  static class FakeIO implements MotorIO {
    double current = 0.0;
    double velocity = 0.0;
    double lastVolts = Double.NaN;

    @Override
    public void updateInputs(MotorInputs inputs) {
      inputs.currentAmps[0] = current;
      inputs.velocity = velocity;
    }

    @Override
    public void setVoltage(double volts) {
      lastVolts = volts;
    }

    @Override
    public void setPosition(double position, double ff) {
      lastVolts = ff;
    }

    @Override
    public void setVelocity(double v, double ff) {}

    @Override
    public void resetPosition(double position) {}

    @Override
    public int motorCount() {
      return 1;
    }
  }

  static PositionMechanism elevador() {
    MotorConfig motor =
        MotorConfig.single("Elev", 5, false, 40, MotorConfig.linear(0.0446, 11.45, 1)).withFollower(6, true);
    PositionMechanismConfig cfg =
        PositionMechanismConfig.builder("Elev")
            .limits(0.0, 1.3)
            .motion(0.8, 2.0)
            .tolerance(0.02)
            .feedforward(0.0, 0.45, 10.2, 0.045)
            .gravity(Gravity.CONSTANT)
            .build();
    return new PositionMechanism(
        new SimMotorIO(motor, PidGains.p(60.0),
            SimPlants.elevator(DCMotor.getNeo(2), 11.45, 10.2, 0.0223, 0.0, 1.3, 0.0)),
        cfg);
  }

  static PositionMechanism brazo() {
    MotorConfig motor = MotorConfig.single("Brazo", 9, false, 40, MotorConfig.angular(60.0));
    PositionMechanismConfig cfg =
        PositionMechanismConfig.builder("Brazo")
            .limits(-1.0, 2.0)
            .startAt(-1.0)
            .motion(4.0, 8.0)
            .tolerance(0.03)
            .feedforward(0.0, 0.5, 1.2, 0.0)
            .gravity(Gravity.COSINE)
            .build();
    return new PositionMechanism(
        new SimMotorIO(motor, new PidGains(15.0, 0.0, 0.3),
            SimPlants.arm(DCMotor.getNeo(1), 60.0, SingleJointedArmSim.estimateMOI(0.5, 4.0), 0.5,
                -1.0, 2.0, -1.0)),
        cfg);
  }

  @Test
  void elevadorSimuladoLlegaYSeQueda() {
    PositionMechanism e = elevador();
    SimHarness.schedule(e.goTo(1.0));
    double t = SimHarness.runUntil(e::isAtGoal, 4.0);
    assertFalse(Double.isNaN(t), "no llegó a 1.0 m");
    SimHarness.runFor(1.0);
    assertEquals(1.0, e.getPosition(), 0.02);
  }

  @Test
  void elevadorNoPasaDelLimite() {
    PositionMechanism e = elevador();
    SimHarness.schedule(e.goTo(5.0));
    SimHarness.runFor(4.0);
    assertEquals(1.3, e.getGoal(), 1e-9);
    assertTrue(e.getPosition() <= 1.3 + 0.02);
  }

  @Test
  void brazoSostieneHorizontal() {
    PositionMechanism b = brazo();
    SimHarness.schedule(b.goTo(0.0));
    double t = SimHarness.runUntil(b::isAtGoal, 3.0);
    assertFalse(Double.isNaN(t), "no llegó a horizontal");
    SimHarness.runFor(2.0);
    assertEquals(0.0, b.getPosition(), 0.03);
  }

  @Test
  void atascoApagaYBloqueaObjetivos() {
    FakeIO io = new FakeIO();
    PositionMechanism m =
        new PositionMechanism(
            io,
            PositionMechanismConfig.builder("M").limits(0, 1).stall(20.0, 0.02, 0.2).build());
    io.current = 30.0;
    SimHarness.runFor(0.3);
    assertEquals(PositionMechanism.Mode.FALLA, m.getMode());
    assertEquals(0.0, io.lastVolts, 1e-9);

    SimHarness.schedule(m.goTo(0.5));
    SimHarness.runFor(0.1);
    assertEquals(PositionMechanism.Mode.FALLA, m.getMode());

    io.current = 0.0;
    SimHarness.schedule(m.resetFault());
    SimHarness.runFor(0.1);
    assertEquals(PositionMechanism.Mode.PERFIL, m.getMode());
  }

  @Test
  void manualSumaLoNecesarioParaSostener() {
    FakeIO io = new FakeIO();
    PositionMechanism m =
        new PositionMechanism(
            io,
            PositionMechanismConfig.builder("M")
                .limits(0, 1)
                .feedforward(0, 0.45, 0, 0)
                .gravity(Gravity.CONSTANT)
                .manualMaxVolts(4.0)
                .build());
    SimHarness.schedule(m.manual(() -> 0.5));
    SimHarness.runFor(0.1);
    assertEquals(PositionMechanism.Mode.MANUAL, m.getMode());
    // applyDeadband reescala: (0.5 - 0.1) / 0.9 del rango manual
    assertEquals(0.45 + (0.5 - 0.1) / 0.9 * 4.0, io.lastVolts, 1e-9);
  }

  @Test
  void gravedadCosenoEsMaximaHorizontalYCeroVertical() {
    PositionMechanismConfig c =
        PositionMechanismConfig.builder("B").limits(-2, 2).feedforward(0, 0.5, 0, 0).gravity(Gravity.COSINE).build();
    assertEquals(0.5, c.gravityVolts(0.0), 1e-9);
    assertEquals(0.0, c.gravityVolts(Math.PI / 2), 1e-9);
  }
}
