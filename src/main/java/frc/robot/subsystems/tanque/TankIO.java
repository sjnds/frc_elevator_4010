package frc.robot.subsystems.tanque;

/** Capa de hardware del tanque. Implementaciones: {@link TankIOSparkMax} y {@link TankIOSim}. */
public interface TankIO {

  class TankIOInputs {
    public double leftAppliedVolts = 0.0;
    public double rightAppliedVolts = 0.0;
    public double leftCurrentAmps = 0.0;
    public double rightCurrentAmps = 0.0;
    /** Solo con encoder (NEO o simulación). Con CIM sin encoder se queda en 0. */
    public double leftPositionMeters = 0.0;
    public double rightPositionMeters = 0.0;
  }

  void updateInputs(TankIOInputs inputs);

  /** Voltaje a cada lado (-12 a 12). */
  void setVoltage(double leftVolts, double rightVolts);

  default void stop() {
    setVoltage(0.0, 0.0);
  }
}
