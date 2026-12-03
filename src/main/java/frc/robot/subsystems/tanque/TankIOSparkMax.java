package frc.robot.subsystems.tanque;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

/** IO real del tanque: 4 SPARK MAX (líder adelante + follower atrás por lado). */
public class TankIOSparkMax implements TankIO {

  private final SparkMax leftLeader;
  private final SparkMax rightLeader;
  private final boolean brushed;

  public TankIOSparkMax(TankConfig cfg) {
    MotorType type = cfg.brushed() ? MotorType.kBrushed : MotorType.kBrushless;
    brushed = cfg.brushed();
    leftLeader = new SparkMax(cfg.leftLeaderId(), type);
    rightLeader = new SparkMax(cfg.rightLeaderId(), type);
    SparkMax leftFollower = new SparkMax(cfg.leftFollowerId(), type);
    SparkMax rightFollower = new SparkMax(cfg.rightFollowerId(), type);

    configure(leftLeader, base(cfg).inverted(cfg.leftInverted()));
    configure(rightLeader, base(cfg).inverted(cfg.rightInverted()));
    configure(leftFollower, base(cfg).follow(leftLeader, cfg.followersOppositeOfLeader()));
    configure(rightFollower, base(cfg).follow(rightLeader, cfg.followersOppositeOfLeader()));
  }

  private static SparkMaxConfig base(TankConfig cfg) {
    SparkMaxConfig c = new SparkMaxConfig();
    c.idleMode(IdleMode.kBrake).smartCurrentLimit(cfg.currentLimitAmps()).voltageCompensation(12.0);
    return c;
  }

  private static void configure(SparkMax spark, com.revrobotics.spark.config.SparkBaseConfig c) {
    spark.configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(TankIOInputs inputs) {
    inputs.leftAppliedVolts = leftLeader.getAppliedOutput() * leftLeader.getBusVoltage();
    inputs.rightAppliedVolts = rightLeader.getAppliedOutput() * rightLeader.getBusVoltage();
    inputs.leftCurrentAmps = leftLeader.getOutputCurrent();
    inputs.rightCurrentAmps = rightLeader.getOutputCurrent();
    if (!brushed) {
      inputs.leftPositionMeters = leftLeader.getEncoder().getPosition();
      inputs.rightPositionMeters = rightLeader.getEncoder().getPosition();
    }
  }

  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    leftLeader.setVoltage(leftVolts);
    rightLeader.setVoltage(rightVolts);
  }
}
