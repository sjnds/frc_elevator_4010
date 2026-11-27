package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.Elevator_constants.*;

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

/**
 * Implementación REAL del elevador: 2 NEO con SPARK MAX por CAN, líder + follower.
 *
 * OJO: es una CLASE que implementa la interfaz (en el código del mentor TankIOHardware
 * quedó como "interface", ver la explicación).
 */
public class ElevatorIOHardware implements ElevatorIO {

  private final SparkMax leader = new SparkMax(LEADER_CAN_ID, MotorType.kBrushless);
  private final SparkMax follower = new SparkMax(FOLLOWER_CAN_ID, MotorType.kBrushless);
  private final RelativeEncoder encoder = leader.getEncoder();
  private final SparkClosedLoopController pid = leader.getClosedLoopController();

  public ElevatorIOHardware() {
    if (LEADER_CAN_ID == FOLLOWER_CAN_ID) {
      throw new IllegalStateException("Líder y follower no pueden tener el mismo CAN ID");
    }

    // ---------- Líder: tiene el PID, los límites y el encoder ----------
    SparkMaxConfig leaderConfig = new SparkMaxConfig();
    leaderConfig
        .idleMode(IdleMode.kBrake) // freno: el elevador no se cae al soltar
        .inverted(LEADER_INVERTED)
        .smartCurrentLimit(CURRENT_LIMIT_AMPS)
        .voltageCompensation(12.0); // el PID se comporta igual aunque la batería baje

    leaderConfig.encoder
        .positionConversionFactor(1.0) // rotaciones del motor (igual que REV Hardware Client)
        .velocityConversionFactor(1.0); // RPM

    leaderConfig.closedLoop
        .pid(kP, kI, kD)
        .outputRange(PID_MIN_OUTPUT, PID_MAX_OUTPUT);

    leaderConfig.softLimit
        .forwardSoftLimit(MAX_POSITION_ROT)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(MIN_POSITION_ROT)
        .reverseSoftLimitEnabled(true);

    // ---------- Follower: solo copia al líder ----------
    SparkMaxConfig followerConfig = new SparkMaxConfig();
    followerConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(CURRENT_LIMIT_AMPS) // el follower también necesita su límite
        .follow(leader, FOLLOWER_OPPOSITE_OF_LEADER);

    // kResetSafeParameters: el CÓDIGO manda, se borra lo que se haya dejado en REV Hardware Client.
    // kPersistParameters: se guarda en la memoria del SPARK por si se reinicia en pleno partido.
    // Se hace UNA sola vez aquí (tarda), nunca dentro de periodic().
    leader.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    follower.configure(followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Al prender, el elevador DEBE estar abajo: esa es la posición 0.
    encoder.setPosition(0.0);
  }

  @Override
  public void setPosition(double positionRot, double feedforwardVolts) {
    pid.setSetpoint(
        positionRot,
        SparkBase.ControlType.kPosition,
        ClosedLoopSlot.kSlot0,
        feedforwardVolts,
        SparkClosedLoopController.ArbFFUnits.kVoltage);
  }

  @Override
  public void setVoltage(double volts) {
    leader.setVoltage(volts); // NUNCA se le manda nada al follower: él sigue al líder solo
  }

  @Override
  public void stop() {
    leader.stopMotor();
  }

  @Override
  public void resetEncoder(double positionRot) {
    encoder.setPosition(positionRot);
  }

  @Override
  public double getPositionRot() {
    return encoder.getPosition();
  }

  @Override
  public double getVelocityRpm() {
    return encoder.getVelocity();
  }

  @Override
  public double getLeaderCurrentAmps() {
    return leader.getOutputCurrent();
  }

  @Override
  public double getFollowerCurrentAmps() {
    return follower.getOutputCurrent();
  }

  @Override
  public double getAppliedVolts() {
    return leader.getAppliedOutput() * leader.getBusVoltage();
  }
}
