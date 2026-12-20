package frc.lib.motor.sim;

/** La física simulada de un mecanismo, en sus propias unidades (metros o radianes). */
public interface SimPlant {
  void setInputVoltage(double volts);

  void update(double dtSeconds);

  double position();

  double velocity();

  /** Corriente total del grupo de motores, en amperes. */
  double currentAmps();
}
