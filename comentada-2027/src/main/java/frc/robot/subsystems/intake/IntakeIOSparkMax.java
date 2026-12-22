package frc.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;

/** IO real del intake: 1 NEO en un SPARK MAX que mueve las 4 ruedas verdes con bandas. */
public class IntakeIOSparkMax implements IntakeIO {

  private final SparkMax spark;
  private final boolean configOk;

  // Crea el SPARK (kBrushless = NEO) y lo configura:
  // - kBrake: al soltar el gatillo las ruedas frenan y el cubo no se resbala.
  // - Límite de corriente: un intake se atora seguido contra el cubo; 30 A protege el NEO.
  // - disableFollowerMode: por si quedó como follower en REV Hardware Client.
  // [2027] El constructor pide primero el bus CAN del Systemcore (Constants.CAN_BUS).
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

  // [2027] Cada lectura de REVLib regresa un Signal: .get() da el valor y .isValid() dice si es
  // reciente. Si el NEO deja de contestar por CAN, configOk se apaga.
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
