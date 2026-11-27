package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import java.util.function.DoubleSupplier;

/**
 * Mueve el elevador con el joystick MIENTRAS se mantiene un botón.
 * Al soltar, se queda sosteniendo la posición donde quedó (no se cae).
 */
public class ElevatorManualComand extends Command {

  private final Elevator elevator;
  private final DoubleSupplier input;

  public ElevatorManualComand(Elevator elevator, DoubleSupplier input) {
    this.elevator = elevator;
    this.input = input;
    addRequirements(elevator);
  }

  @Override
  public void execute() {
    elevator.manual(input.getAsDouble());
  }

  @Override
  public void end(boolean interrupted) {
    elevator.holdCurrentPosition();
  }
}
