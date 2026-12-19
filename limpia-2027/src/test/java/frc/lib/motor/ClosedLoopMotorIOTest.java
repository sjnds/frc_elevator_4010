package frc.lib.motor;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

class ClosedLoopMotorIOTest {
  /** Motor falso: la posición la pone la prueba y guarda el último voltaje enviado. */
  static class FakeIO extends ClosedLoopMotorIO {
    double position = 0.0;
    double[] lastVolts;

    FakeIO(PidGains gains) {
      super(MotorConfig.single("Falso", 1, false, 30, 1.0).withFollower(2, false), gains);
    }

    @Override
    protected void readSensors(MotorInputs inputs) {
      inputs.position = position;
    }

    @Override
    protected void writeVoltages(double[] volts) {
      lastVolts = volts.clone();
    }

    @Override
    public void resetPosition(double p) {
      position = p;
    }
  }

  private final MotorInputs inputs = new MotorInputs(2);

  @Test
  void voltajeSeRecortaA12() {
    FakeIO io = new FakeIO(PidGains.ZERO);
    io.setVoltage(20.0);
    io.updateInputs(inputs);
    assertArrayEquals(new double[] {12.0, 12.0}, io.lastVolts, 1e-9);
  }

  @Test
  void limiteSuaveNoDejaSalir() {
    FakeIO io = new FakeIO(PidGains.ZERO);
    io.setSoftLimits(0.0, 1.0);
    io.position = 1.0;
    io.setVoltage(5.0);
    io.updateInputs(inputs);
    assertEquals(0.0, io.lastVolts[0], 1e-9);
    io.setVoltage(-5.0);
    io.updateInputs(inputs);
    assertEquals(-5.0, io.lastVolts[0], 1e-9);
  }

  @Test
  void sinLimitesEnModoPrueba() {
    FakeIO io = new FakeIO(PidGains.ZERO);
    io.setSoftLimits(0.0, 1.0);
    io.setSoftLimitsEnabled(false);
    io.position = 1.0;
    io.setVoltage(5.0);
    io.updateInputs(inputs);
    assertEquals(5.0, io.lastVolts[0], 1e-9);
  }

  @Test
  void pidDePosicionMasFeedforward() {
    FakeIO io = new FakeIO(PidGains.p(10.0));
    io.position = 0.2;
    io.setPosition(0.5, 1.0);
    io.updateInputs(inputs);
    assertEquals(10.0 * 0.3 + 1.0, io.lastVolts[0], 1e-9);
  }

  @Test
  void unSoloMotorDejaLosDemasEnCero() {
    FakeIO io = new FakeIO(PidGains.ZERO);
    io.setSingleMotorVoltage(1, 3.0);
    io.updateInputs(inputs);
    assertArrayEquals(new double[] {0.0, 3.0}, io.lastVolts, 1e-9);
    assertThrows(IllegalArgumentException.class, () -> io.setSingleMotorVoltage(2, 3.0));
  }
}
