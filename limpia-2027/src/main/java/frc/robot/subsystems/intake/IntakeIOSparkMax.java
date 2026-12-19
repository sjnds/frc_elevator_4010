package frc.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants;

public class IntakeIOSparkMax implements IntakeIO {
  private final SparkMax spark;
  private final boolean configOk;

  public IntakeIOSparkMax() {
    spark = new SparkMax(Constants.CAN_BUS, IntakeConstants.CAN_ID, MotorType.kBrushless);
    SparkMaxConfig c = new SparkMaxConfig();
    c.disableFollowerMode();
    c.idleMode(IdleMode.kBrake)
        .inverted(IntakeConstants.INVERTED)
        .smartCurrentLimit(IntakeConstants.CURRENT_LIMIT_AMPS)
        .voltageCompensation(12.0);
    configOk =
        spark.configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
            == REVLibError.kOk;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.appliedVolts = spark.getAppliedOutput().get() * spark.getBusVoltage().get();
    inputs.currentAmps = spark.getOutputCurrent().get();
    inputs.velocityRpm = spark.getEncoder().getVelocity().get();
    inputs.tempCelsius = spark.getMotorTemperature().get();
    inputs.configOk = configOk && spark.getOutputCurrent().isValid();
  }

  @Override
  public void setVoltage(double volts) {
    spark.setVoltage(volts);
  }
}
