package frc.robot;

import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorComand;
import frc.robot.subsystems.elevator.ElevatorManualComand;
import frc.robot.subsystems.elevator.Elevator_constants;

/**
 * Control del piloto en el puerto 0 del Driver Station.
 *
 * Logitech F310 / F710: pon el switch de atrás (o de arriba) en "X" (modo XInput).
 * Así el control se comporta igual que uno de Xbox y los botones A/B/X/Y, LB y
 * Start de este archivo coinciden. En modo "D" los números de botón cambian y no funcionaría.
 *
 * Aquí viven TODOS los botones. RobotContainer solo crea los subsistemas y se los pasa.
 * Cuando el tanque tenga código, se agrega un método configureTank(...) igual.
 */
public class Controller {

  public static final int DRIVER_PORT = 0;

  private final CommandXboxController driver = new CommandXboxController(DRIVER_PORT);

  public Controller(Elevator elevator) {
    configureElevator(elevator);
  }

  private void configureElevator(Elevator elevator) {
    // Alturas fijas
    driver.a().onTrue(new ElevatorComand(elevator, Elevator_constants.POSITION_BOTTOM));
    driver.b().onTrue(new ElevatorComand(elevator, Elevator_constants.POSITION_MIDDLE));
    driver.y().onTrue(new ElevatorComand(elevator, Elevator_constants.POSITION_TOP));

    // Manual: mantener LB y mover el stick izquierdo (arriba = subir)
    driver.leftBumper().whileTrue(new ElevatorManualComand(elevator, () -> -driver.getLeftY()));

    // Re-zerear (solo con el elevador abajo). Funciona incluso deshabilitado.
    driver.start().onTrue(Commands.runOnce(elevator::zeroEncoder, elevator).ignoringDisable(true));
  }

  /** Por si otro código necesita leer el control directamente. */
  public CommandXboxController getDriver() {
    return driver;
  }
}
