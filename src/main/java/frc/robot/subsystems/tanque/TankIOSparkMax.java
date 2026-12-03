package frc.robot.subsystems.tanque;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

/**
 * IO real del tanque: 4 SPARK MAX. NO se usa el modo follower: el roboRIO manda el voltaje a
 * cada motor y cada uno tiene su propia inversión (de {@link frc.robot.Constants}). Así no hay
 * dudas de "invertido respecto a quién".
 */
public class TankIOSparkMax implements TankIO {

  private final SparkMax[] sparks = new SparkMax[4];
  private final boolean brushed;
  private final boolean[] configOk = new boolean[4];

  public TankIOSparkMax(TankConfig cfg) {
    brushed = cfg.brushed();
    MotorType type = brushed ? MotorType.kBrushed : MotorType.kBrushless;
    TankMotor[] motores = cfg.motores();
    for (int i = 0; i < 4; i++) {
      sparks[i] = new SparkMax(motores[i].canId(), type);
      SparkMaxConfig c = new SparkMaxConfig();
      c.idleMode(IdleMode.kBrake)
          .smartCurrentLimit(cfg.currentLimitAmps())
          .voltageCompensation(12.0)
          .inverted(motores[i].invertido());
      // Borra cualquier "follower" que se haya guardado antes con REV Hardware Client.
      c.disableFollowerMode();
      // kResetSafeParameters: primero regresa el SPARK a fábrica, luego aplica esta config;
      // kPersistParameters: la guarda (Burn Flash) para que quede igual al apagar.
      configOk[i] =
          sparks[i].configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
              == REVLibError.kOk;
    }
  }

  @Override
  public void updateInputs(TankIOInputs inputs) {
    for (int i = 0; i < 4; i++) {
      inputs.motorVolts[i] = sparks[i].getAppliedOutput() * sparks[i].getBusVoltage();
      inputs.motorAmps[i] = sparks[i].getOutputCurrent();
      inputs.motorFalla[i] = sparks[i].hasActiveFault();
      inputs.motorConfigOk[i] = configOk[i];
    }
    inputs.leftAppliedVolts = inputs.motorVolts[0];
    inputs.rightAppliedVolts = inputs.motorVolts[2];
    inputs.leftCurrentAmps = inputs.motorAmps[0] + inputs.motorAmps[1];
    inputs.rightCurrentAmps = inputs.motorAmps[2] + inputs.motorAmps[3];
    if (!brushed) {
      inputs.leftPositionMeters = sparks[0].getEncoder().getPosition();
      inputs.rightPositionMeters = sparks[2].getEncoder().getPosition();
    }
  }

  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    sparks[0].setVoltage(leftVolts);
    sparks[1].setVoltage(leftVolts);
    sparks[2].setVoltage(rightVolts);
    sparks[3].setVoltage(rightVolts);
  }

  @Override
  public void setMotorVoltage(int indice, double volts) {
    for (int i = 0; i < 4; i++) {
      sparks[i].setVoltage(i == indice ? volts : 0.0);
    }
  }
}
