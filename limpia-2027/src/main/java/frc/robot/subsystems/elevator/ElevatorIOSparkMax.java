package frc.robot.subsystems.elevator;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants;
import org.wpilib.math.controller.PIDController;

public class ElevatorIOSparkMax implements ElevatorIO {
  private final SparkMax[] sparks = new SparkMax[2];
  private final RelativeEncoder encoder;
  private final PIDController pid;
  private final ElevatorConfig cfg;
  private final double metersPerRot;
  private final boolean[] configOk = new boolean[2];
  private boolean limitsEnabled = true;

  private boolean closedLoop = false;
  private double setpointMeters = 0.0;
  private double feedforwardVolts = 0.0;
  private final double[] commandedVolts = new double[2];

  public ElevatorIOSparkMax(ElevatorConfig cfg) {
    this.cfg = cfg;
    this.metersPerRot = cfg.metersPerMotorRotation();
    sparks[0] = new SparkMax(Constants.CAN_BUS, cfg.leaderCanId(), MotorType.kBrushless);
    sparks[1] = new SparkMax(Constants.CAN_BUS, cfg.followerCanId(), MotorType.kBrushless);
    configOk[0] = configure(sparks[0], cfg.leaderInverted());
    configOk[1] = configure(sparks[1], cfg.followerInverted());
    encoder = sparks[0].getEncoder();
    resetPosition(cfg.minHeightMeters());
    pid = new PIDController(cfg.kP(), cfg.kI(), cfg.kD());
  }

  private boolean configure(SparkMax spark, boolean inverted) {
    SparkMaxConfig c = new SparkMaxConfig();
    c.disableFollowerMode();
    c.idleMode(IdleMode.kBrake)
        .inverted(inverted)
        .smartCurrentLimit(cfg.currentLimitAmps())
        .voltageCompensation(12.0);
    c.softLimit.forwardSoftLimitEnabled(false).reverseSoftLimitEnabled(false);
    REVLibError r =
        spark.configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    return r == REVLibError.kOk;
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = encoder.getPosition().get() * metersPerRot;
    inputs.velocityMps = rpmToMps(encoder.getVelocity().get());

    if (closedLoop) {
      double volts = pid.calculate(inputs.positionMeters, setpointMeters) + feedforwardVolts;
      commandedVolts[0] = volts;
      commandedVolts[1] = volts;
    }
    for (int i = 0; i < 2; i++) {
      double v = applyLimits(commandedVolts[i], inputs.positionMeters);
      sparks[i].setVoltage(Math.clamp(v, -12.0, 12.0));
    }

    inputs.appliedVolts = sparks[0].getAppliedOutput().get() * sparks[0].getBusVoltage().get();
    inputs.followerAppliedVolts =
        sparks[1].getAppliedOutput().get() * sparks[1].getBusVoltage().get();
    inputs.leaderCurrentAmps = sparks[0].getOutputCurrent().get();
    inputs.followerCurrentAmps = sparks[1].getOutputCurrent().get();
    inputs.leaderTempCelsius = sparks[0].getMotorTemperature().get();
    inputs.leaderFalla = sparks[0].hasActiveFault().get();
    inputs.followerFalla = sparks[1].hasActiveFault().get();
    inputs.leaderConfigOk = configOk[0] && sparks[0].getOutputCurrent().isValid();
    inputs.followerConfigOk = configOk[1] && sparks[1].getOutputCurrent().isValid();
    inputs.followerVelocityMps = rpmToMps(sparks[1].getEncoder().getVelocity().get());
  }

  private double rpmToMps(double motorRpm) {
    return motorRpm * metersPerRot / 60.0;
  }

  private double applyLimits(double volts, double position) {
    if (!limitsEnabled) {
      return volts;
    }
    if (position >= cfg.maxHeightMeters() && volts > 0) {
      return 0.0;
    }
    if (position <= cfg.minHeightMeters() && volts < 0) {
      return 0.0;
    }
    return volts;
  }

  @Override
  public void setPositionSetpoint(double positionMeters, double feedforwardVolts) {
    if (!closedLoop) {
      pid.reset();
    }
    closedLoop = true;
    setpointMeters = cfg.clampHeight(positionMeters);
    this.feedforwardVolts = feedforwardVolts;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    commandedVolts[0] = volts;
    commandedVolts[1] = volts;
  }

  @Override
  public void setMotorVoltage(int indice, double volts) {
    closedLoop = false;
    commandedVolts[0] = indice == 0 ? volts : 0.0;
    commandedVolts[1] = indice == 1 ? volts : 0.0;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }

  @Override
  public void resetPosition(double positionMeters) {
    encoder.setPosition(positionMeters / metersPerRot);
  }

  @Override
  public void setSoftLimitsEnabled(boolean enabled) {
    limitsEnabled = enabled;
  }
}
