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

  /** Solo para el modo Test: apaga/prende los límites de recorrido del SPARK MAX. */
  default void setSoftLimitsEnabled(boolean enabled) {}
}
