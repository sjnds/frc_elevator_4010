package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;

/**
 * Lleva el elevador a una posición y termina cuando llega
 * (mismo estilo que DriveComand del mentor).
 *
 * Al terminar, el SPARK MAX sigue sosteniendo esa posición él solo con su PID.
 */
public class ElevatorComand extends Command {

  private final Elevator elevator;
  private final double targetRot;

  public ElevatorComand(Elevator elevator, double targetRot) {
    this.elevator = elevator;
    this.targetRot = targetRot;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    elevator.setTarget(targetRot);
  }

  @Override
  public boolean isFinished() {
    return elevator.atTarget();
  }
}
