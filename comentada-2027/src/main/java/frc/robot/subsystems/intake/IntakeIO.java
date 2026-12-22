package frc.robot.subsystems.intake;

/**
 * Capa de hardware del intake (las ruedas verdes que agarran el cubo).
 * Implementaciones: {@link IntakeIOSparkMax} (robot) y {@link IntakeIOSim} (computadora).
 */
public interface IntakeIO {

  /** Lo que se lee del motor cada 20 ms. */
  class IntakeIOInputs {
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    /** Velocidad del NEO en RPM (vueltas por minuto). */
    public double velocityRpm = 0.0;
    public double tempCelsius = 0.0;
    /** false = el SPARK no contestó al configurarlo (CAN ID mal, sin cable CAN o sin energía). */
    public boolean configOk = true;
  }

  void updateInputs(IntakeIOInputs inputs);

  /** Voltaje a las ruedas: positivo = agarrar, negativo = soltar. */
  void setVoltage(double volts);

  default void stop() {
    setVoltage(0.0);
  }
}
