package frc.robot.subsystems.elevator;

public interface ElevatorIO {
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

    public boolean leaderConfigOk = true;
    public boolean followerConfigOk = true;
    public double followerVelocityMps = 0.0;
  }

  void updateInputs(ElevatorIOInputs inputs);

  void setPositionSetpoint(double positionMeters, double feedforwardVolts);

  void setVoltage(double volts);

  void stop();

  void resetPosition(double positionMeters);

  default void setMotorVoltage(int indice, double volts) {
    setVoltage(volts);
  }

  default void setSoftLimitsEnabled(boolean enabled) {}
}
