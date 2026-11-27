package frc.robot.subsystems.elevator;

/**
 * Interfaz de hardware del elevador (mismo patrón que TankIO del mentor).
 *
 * El subsistema solo habla con esta interfaz, nunca con los SPARK MAX directamente.
 * Así se puede cambiar el hardware (o hacer una simulación) sin tocar la lógica.
 */
public interface ElevatorIO {

  /** Manda al líder a una posición (rotaciones) usando el PID del SPARK MAX. */
  void setPosition(double positionRot, double feedforwardVolts);

  /** Manda un voltaje directo al líder (modo manual). */
  void setVoltage(double volts);

  /** Apaga los motores. */
  void stop();

  /** Pone el encoder en un valor (por ejemplo 0 cuando el elevador está abajo). */
  void resetEncoder(double positionRot);

  double getPositionRot();

  double getVelocityRpm();

  double getLeaderCurrentAmps();

  double getFollowerCurrentAmps();

  double getAppliedVolts();
}
