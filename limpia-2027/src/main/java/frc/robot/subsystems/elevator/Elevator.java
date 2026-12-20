package frc.robot.subsystems.elevator;

import frc.lib.mechanism.PositionMechanism;
import frc.lib.motor.MotorIO;
import org.wpilib.command2.Command;

/**
 * El elevador de ROBOT1. Toda la lógica (perfil, feedforward, modos, atasco, telemetría) vive en
 * {@link PositionMechanism}; aquí solo quedan las alturas con nombre.
 */
public class Elevator extends PositionMechanism {
  public Elevator(MotorIO io, ElevatorConfig cfg) {
    super(io, cfg.mechanismConfig());
  }

  public Command goTo(ElevatorHeight height) {
    return goTo(height.meters).withName("Elevador a " + height);
  }

  public double getHeightMeters() {
    return getPosition();
  }
}
