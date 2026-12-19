package frc.robot.subsystems.tanque;

public interface TankIO {
  class TankIOInputs {
    public double leftAppliedVolts = 0.0;
    public double rightAppliedVolts = 0.0;
    public double leftCurrentAmps = 0.0;
    public double rightCurrentAmps = 0.0;

    public double leftPositionMeters = 0.0;
    public double rightPositionMeters = 0.0;

    public double[] motorVolts = new double[4];
    public double[] motorAmps = new double[4];
    public boolean[] motorFalla = new boolean[4];

    public boolean[] motorConfigOk = {true, true, true, true};
  }

  void updateInputs(TankIOInputs inputs);

  void setVoltage(double leftVolts, double rightVolts);

  void setMotorVoltage(int indice, double volts);

  default void stop() {
    setVoltage(0.0, 0.0);
  }
}
