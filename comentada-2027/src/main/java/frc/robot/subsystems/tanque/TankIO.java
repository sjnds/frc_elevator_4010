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
    /** Por motor, en el orden de {@link TankConfig#motores()}. */
    public double[] motorVolts = new double[4];
    public double[] motorAmps = new double[4];
    public boolean[] motorFalla = new boolean[4];
    /** false = ese SPARK no contestó al configurarlo (CAN ID mal, sin cable CAN o sin energía). */
    public boolean[] motorConfigOk = {true, true, true, true};
  }

  void updateInputs(TankIOInputs inputs);

  /** Voltaje a cada lado (-12 a 12). Los dos motores del lado reciben el mismo voltaje. */
  void setVoltage(double leftVolts, double rightVolts);

  /** Prueba: mueve UN solo motor (índice 0-3) y deja los demás en 0. */
  void setMotorVoltage(int indice, double volts);

  default void stop() {
    setVoltage(0.0, 0.0);
  }
}
