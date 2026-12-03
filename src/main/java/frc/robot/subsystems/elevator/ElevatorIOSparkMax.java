package frc.robot.subsystems.elevator;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

/** IO real: 2 NEO + 2 SPARK MAX por CAN (líder/follower), REVLib 2026. */
public class ElevatorIOSparkMax implements ElevatorIO {

  private final SparkMax leader;
  private final SparkMax follower;
  private final RelativeEncoder encoder;
  private final SparkClosedLoopController controller;

  public ElevatorIOSparkMax(ElevatorConfig cfg) {
    leader = new SparkMax(cfg.leaderCanId(), MotorType.kBrushless);
    follower = new SparkMax(cfg.followerCanId(), MotorType.kBrushless);
    encoder = leader.getEncoder();
    controller = leader.getClosedLoopController();

    leader.configure(
        buildLeaderConfig(cfg), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    follower.configure(
        buildFollowerConfig(cfg), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    encoder.setPosition(cfg.minHeightMeters()); // al prender, el carro debe estar abajo
  }

  /** Configuración del líder. Separada en un método para leerla (y probarla) fácil. */
  static SparkMaxConfig buildLeaderConfig(ElevatorConfig cfg) {
    double metersPerRot = cfg.metersPerMotorRotation();
    SparkMaxConfig c = new SparkMaxConfig();
    c.disableFollowerMode(); // por si en REV Hardware Client quedó como follower
    c.idleMode(IdleMode.kBrake)
        .inverted(cfg.leaderInverted())
        .smartCurrentLimit(cfg.currentLimitAmps())
        .voltageCompensation(12.0);
    c.encoder
        .positionConversionFactor(metersPerRot) // rotaciones -> metros
        .velocityConversionFactor(metersPerRot / 60.0); // RPM -> m/s
    c.closedLoop.pid(cfg.kP(), cfg.kI(), cfg.kD()).outputRange(-1.0, 1.0);
    c.softLimit
        .forwardSoftLimit(cfg.maxHeightMeters())
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(cfg.minHeightMeters())
        .reverseSoftLimitEnabled(true);
    return c;
  }

  /** El follower solo copia al líder; su único ajuste propio es freno y corriente. */
  SparkMaxConfig buildFollowerConfig(ElevatorConfig cfg) {
    SparkMaxConfig c = new SparkMaxConfig();
    c.idleMode(IdleMode.kBrake)
        .smartCurrentLimit(cfg.currentLimitAmps())
        .follow(leader, cfg.followerOppositeOfLeader());
    return c;
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = encoder.getPosition();
    inputs.velocityMps = encoder.getVelocity();
    inputs.appliedVolts = leader.getAppliedOutput() * leader.getBusVoltage();
    inputs.leaderCurrentAmps = leader.getOutputCurrent();
    inputs.followerCurrentAmps = follower.getOutputCurrent();
    inputs.leaderTempCelsius = leader.getMotorTemperature();
    inputs.followerAppliedVolts = follower.getAppliedOutput() * follower.getBusVoltage();
    inputs.leaderFalla = leader.hasActiveFault();
    inputs.followerFalla = follower.hasActiveFault();
  }

  @Override
  public void setSoftLimitsEnabled(boolean enabled) {
    SparkMaxConfig c = new SparkMaxConfig();
    c.softLimit.forwardSoftLimitEnabled(enabled).reverseSoftLimitEnabled(enabled);
    leader.configure(c, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void setPositionSetpoint(double positionMeters, double feedforwardVolts) {
    controller.setSetpoint(
        positionMeters,
        SparkBase.ControlType.kPosition,
        ClosedLoopSlot.kSlot0,
        feedforwardVolts,
        SparkClosedLoopController.ArbFFUnits.kVoltage);
  }

  @Override
  public void setVoltage(double volts) {
    leader.setVoltage(volts);
  }

  @Override
  public void stop() {
    leader.stopMotor();
  }

  @Override
  public void resetPosition(double positionMeters) {
    encoder.setPosition(positionMeters);
  }
}
