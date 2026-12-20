package frc.robot.subsystems.intake;

import frc.lib.mechanism.RollerMechanism;
import frc.lib.motor.MotorConfig;
import frc.lib.motor.MotorIO;
import frc.robot.Constants.IntakeConstants;
import org.wpilib.math.util.UnitConversions;

/**
 * El intake de ROBOT1: un NEO que agarra el cubo y lo detecta por corriente. La lógica vive en
 * {@link RollerMechanism}.
 */
public class Intake extends RollerMechanism {
  /** Un NEO; posición en radianes de la rueda. */
  public static final MotorConfig MOTOR =
      MotorConfig.single(
          "Intake",
          IntakeConstants.CAN_ID,
          IntakeConstants.INVERTED,
          IntakeConstants.CURRENT_LIMIT_AMPS,
          MotorConfig.angular(IntakeConstants.GEAR_RATIO));

  public static final Config CONFIG =
      new Config(
          "Intake",
          IntakeConstants.INTAKE_VOLTS,
          IntakeConstants.OUTTAKE_VOLTS,
          IntakeConstants.HOLD_VOLTS,
          IntakeConstants.PIECE_CURRENT_AMPS,
          UnitConversions.rotationsPerMinuteToRadiansPerSecond(IntakeConstants.PIECE_MAX_RPM)
              / IntakeConstants.GEAR_RATIO,
          IntakeConstants.PIECE_TIME_SECONDS);

  public Intake(MotorIO io) {
    super(io, CONFIG);
  }
}
