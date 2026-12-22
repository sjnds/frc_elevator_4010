package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorHeight;
import frc.robot.subsystems.intake.Intake;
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
 * X                               elevador a PISO (altura para agarrar cubos del piso)
 * Gatillo derecho / izquierdo     elevador manual subir / bajar
 * Start                           re-zerear elevador (solo con el carro abajo)
 * RB (mantener)                   intake agarrar cubo (se queda sosteniéndolo)
 * LB (mantener)                   intake soltar cubo cuando el elevador ya llegó a su altura
 * LB + Back                       soltar YA, sin esperar al elevador (emergencia)
 *
 * MODO TEST del Driver Station (probar un motor del tanque a la vez, 3 V):
 * LB + flecha arriba   motor 1 (izq adelante)     RB + flecha arriba   motor 3 (der adelante)
 * LB + flecha abajo    motor 2 (izq atrás)        RB + flecha abajo    motor 4 (der atrás)
 * </pre>
 */
public class Controller {

  public static final int DRIVER_PORT = Constants.DRIVER_CONTROLLER_PORT;
  private static final double TRIGGER_THRESHOLD = 0.1;
  private static final double TEST_VOLTS = Constants.TankConstants.TEST_VOLTS;

  private final CommandXboxController driver = new CommandXboxController(DRIVER_PORT);

  // Recibe los subsistemas y conecta cada botón con un comando. Aquí NO se mueven motores:
  // solo se dice "cuando pase X, corre el comando Y".
  public Controller(Elevator elevator, Tank tank, Intake intake) {
    configureTank(tank);
    configureElevator(elevator);
    configureMotorTest(tank, elevator);
    configureIntake(intake, elevator);
  }

  /** Solo en modo Test: cada combinación mueve UN motor para ver cuál falla o va al revés. */
  // Pruebas de motores, SOLO en modo Test del Driver Station.
  // RobotModeTriggers.test() es un Trigger que vale true cuando el robot está en Test.
  // .and(...) combina condiciones: "en Test Y con LB apretado Y flecha arriba".
  // .whileTrue(cmd) = corre el comando mientras se cumpla y lo cancela al soltar.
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

  // setDefaultCommand = el comando que corre cuando nadie más usa el tanque (o sea, siempre en teleop).
  // Los sticks dan -1 (arriba) a +1 (abajo), por eso se usa el signo menos: arriba = avanzar.
  // Intake, solo en Teleop (en Test los bumpers se usan para probar motores).
  // RB = agarrar mientras lo aprietas (al detectar el cubo baja solo a "sostener").
  // LB = soltar mientras lo aprietas, pero espera a que el elevador llegue.
  // X en modo Test = probar el NEO del intake a 3 V.
  private void configureIntake(Intake intake, Elevator elevator) {
    Trigger teleop = RobotModeTriggers.teleop();
    teleop.and(driver.rightBumper()).whileTrue(intake.agarrar());
    // LB no suelta a ciegas: espera a que el elevador llegue a su altura (elevator.atGoal).
    // LB + Back = soltar YA, por si el elevador se atora o se queda corto y nunca llega.
    // .or(...) = basta con que se cumpla UNA de las dos.
    teleop
        .and(driver.leftBumper())
        .whileTrue(intake.soltarCuando(elevator.atGoal.or(driver.back())));
    // X en Teleop: bajar el elevador a la altura de agarrar del piso.
    // (En modo Test, X prueba el NEO del intake; por eso va separado por modo.)
    RobotModeTriggers.test()
        .and(driver.x())
        .whileTrue(intake.probar(Constants.IntakeConstants.TEST_VOLTS));
  }

  private void configureTank(Tank tank) {
    tank.setDefaultCommand(tank.arcadeDrive(() -> -driver.getLeftY(), () -> -driver.getRightX()));
  }

  // onTrue(cmd) = arranca el comando UNA vez al apretar (no hay que dejarlo apretado).
  // whileTrue(cmd) = corre mientras está apretado.
  // Ejemplo: B → onTrue(goTo(MEDIO)): aprietas una vez y el elevador sube solo hasta 0.55 m.
  private void configureElevator(Elevator elevator) {
    driver.a().onTrue(elevator.goTo(ElevatorHeight.ABAJO));
    driver.b().onTrue(elevator.goTo(ElevatorHeight.MEDIO));
    driver.y().onTrue(elevator.goTo(ElevatorHeight.ARRIBA));
    RobotModeTriggers.teleop().and(driver.x()).onTrue(elevator.goTo(ElevatorHeight.PISO));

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
