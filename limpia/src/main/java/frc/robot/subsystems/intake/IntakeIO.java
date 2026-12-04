package frc.robot.subsystems.intake;

public interface IntakeIO {
  class IntakeIOInputs {
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;

    public double velocityRpm = 0.0;
    public double tempCelsius = 0.0;

    public boolean configOk = true;
  }

  void updateInputs(IntakeIOInputs inputs);

  void setVoltage(double volts);

  default void stop() {
    setVoltage(0.0);
  }
}
