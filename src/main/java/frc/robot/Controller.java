package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorHeight;
import frc.robot.subsystems.tanque.Tank;

/**
 * Control del piloto en el puerto 0 del Driver Station. Aquí viven TODOS los botones.
 *
 * Logitech F310 / F710: switch en "X" (modo XInput) para que se comporte como Xbox.
 *
 * <pre>
 * Stick izquierdo (arriba/abajo)  avanzar / retroceder
 * Stick derecho (izq/der)         girar
 * A / B / Y                       elevador ABAJO / MEDIO / ARRIBA
 * Gatillo derecho / izquierdo     elevador manual subir / bajar
 * Start                           re-zerear elevador (solo con el carro abajo)
 * </pre>
 */
public class Controller {

  public static final int DRIVER_PORT = 0;
  private static final double TRIGGER_THRESHOLD = 0.1;

  private final CommandXboxController driver = new CommandXboxController(DRIVER_PORT);

  public Controller(Elevator elevator, Tank tank) {
    configureTank(tank);
    configureElevator(elevator);
  }

  private void configureTank(Tank tank) {
    tank.setDefaultCommand(tank.arcadeDrive(() -> -driver.getLeftY(), () -> -driver.getRightX()));
  }

  private void configureElevator(Elevator elevator) {
    driver.a().onTrue(elevator.goTo(ElevatorHeight.ABAJO));
    driver.b().onTrue(elevator.goTo(ElevatorHeight.MEDIO));
    driver.y().onTrue(elevator.goTo(ElevatorHeight.ARRIBA));

    // Gatillos: así el manual del elevador no choca con los sticks del tanque.
    Trigger manual =
        driver
            .rightTrigger(TRIGGER_THRESHOLD)
            .or(driver.leftTrigger(TRIGGER_THRESHOLD));
    manual.whileTrue(
        elevator.manual(() -> driver.getRightTriggerAxis() - driver.getLeftTriggerAxis()));

    driver.start().onTrue(elevator.zero());
  }

  public CommandXboxController getDriver() {
    return driver;
  }
}
