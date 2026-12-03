package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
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
 *
 * MODO TEST del Driver Station (probar un motor del tanque a la vez, 3 V):
 * LB + flecha arriba   motor 1 (izq adelante)     RB + flecha arriba   motor 3 (der adelante)
 * LB + flecha abajo    motor 2 (izq atrás)        RB + flecha abajo    motor 4 (der atrás)
 * </pre>
 */
public class Controller {

  public static final int DRIVER_PORT = 0;
  private static final double TRIGGER_THRESHOLD = 0.1;
  private static final double TEST_VOLTS = 3.0;

  private final CommandXboxController driver = new CommandXboxController(DRIVER_PORT);

  public Controller(Elevator elevator, Tank tank) {
    configureTank(tank);
    configureElevator(elevator);
    configureMotorTest(tank, elevator);
  }

  /** Solo en modo Test: cada combinación mueve UN motor para ver cuál falla o va al revés. */
  private void configureMotorTest(Tank tank, Elevator elevator) {
    Trigger test = RobotModeTriggers.test();
    Trigger sinBumpers = driver.leftBumper().or(driver.rightBumper()).negate();
    test.and(sinBumpers).and(driver.povRight()).whileTrue(elevator.probar(TEST_VOLTS));
    test.and(sinBumpers).and(driver.povLeft()).whileTrue(elevator.probar(-TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.povRight()).whileTrue(elevator.probarMotor(0, TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.povLeft()).whileTrue(elevator.probarMotor(0, -TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.povRight()).whileTrue(elevator.probarMotor(1, TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.povLeft()).whileTrue(elevator.probarMotor(1, -TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.povUp()).whileTrue(tank.probarMotor(0, TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.povDown()).whileTrue(tank.probarMotor(1, TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.povUp()).whileTrue(tank.probarMotor(2, TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.povDown()).whileTrue(tank.probarMotor(3, TEST_VOLTS));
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
