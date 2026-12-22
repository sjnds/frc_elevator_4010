package frc.robot.subsystems.elevator;

/**
 * Capa de hardware (IO) del elevador.
 *
 * El subsistema SOLO conoce esta interfaz. Hay dos implementaciones:
 * {@link ElevatorIOSparkMax} (robot real) y {@link ElevatorIOSim} (simulación en la Mac).
 * Si el día de mañana cambian a Kraken/TalonFX o a REVLib 2027, solo se escribe otra
 * implementación de esta interfaz; la lógica, los comandos y los botones no cambian.
 */
public interface ElevatorIO {

  /** Datos que el hardware reporta en cada ciclo. Se llenan en {@link #updateInputs}. */
  class ElevatorIOInputs {
    public double positionMeters = 0.0;
    public double velocityMps = 0.0;
    public double appliedVolts = 0.0;
    public double leaderCurrentAmps = 0.0;
    public double followerCurrentAmps = 0.0;
    public double leaderTempCelsius = 0.0;
    public double followerAppliedVolts = 0.0;
    public boolean leaderFalla = false;
    public boolean followerFalla = false;
    /** false = ese SPARK no contestó al configurarlo (CAN ID mal, sin cable CAN o sin energía). */
    public boolean leaderConfigOk = true;
    public boolean followerConfigOk = true;
    public double followerVelocityMps = 0.0;
  }

  /** Lee sensores y actualiza {@code inputs}. Se llama una vez cada 20 ms. */
  void updateInputs(ElevatorIOInputs inputs);

  /** Posición objetivo (m) con el PID del controlador + feedforward en volts. */
  void setPositionSetpoint(double positionMeters, double feedforwardVolts);

  /** Voltaje directo (modo manual). */
  void setVoltage(double volts);

  void stop();

  /** Fija el valor actual del encoder (m). */
  void resetPosition(double positionMeters);

  /** Prueba: mueve UN solo NEO (0 = ID 5, 1 = ID 6). */
  default void setMotorVoltage(int indice, double volts) {
    setVoltage(volts);
  }

  /** Solo para el modo Utility: apaga/prende los límites de recorrido (en software). */
  default void setSoftLimitsEnabled(boolean enabled) {}
}
