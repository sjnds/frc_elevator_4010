package frc.robot;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorHeight;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.tanque.Tank;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;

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
 * Menu (antes Start)              re-zerear elevador (solo con el carro abajo)
 * RB (mantener)                   intake agarrar cubo (se queda sosteniéndolo)
 * LB (mantener)                   intake soltar cubo cuando el elevador ya llegó a su altura
 * LB + View (antes Back)          soltar YA, sin esperar al elevador (emergencia)
 *
 * MODO UTILITY (antes TEST) del Driver Station (probar un motor del tanque a la vez, 3 V):
 * LB + flecha arriba   motor 1 (izq adelante)     RB + flecha arriba   motor 3 (der adelante)
 * LB + flecha abajo    motor 2 (izq atrás)        RB + flecha abajo    motor 4 (der atrás)
 * </pre>
 *
 * <p>[2027] Cambios de nombres en CommandXboxController: start() ahora es menu() (mismo botón
 * físico, el de tres rayitas), las flechas son dpadUp()/dpadDown()/dpadLeft()/dpadRight() en
 * vez de povUp()..., y los gatillos se leen con getRightTrigger()/getLeftTrigger() en vez de
 * getRightTriggerAxis(). El modo Test ahora se llama Utility: RobotModeTriggers.utility().
 * WPILib 2027 también trae CommandLogitechF310Controller por si algún día usan el F310 sin
 * el switch en X.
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

  /** Solo en modo Utility: cada combinación mueve UN motor para ver cuál falla o va al revés. */
  // Pruebas de motores, SOLO en modo Utility del Driver Station (antes "Test").
  // RobotModeTriggers.utility() es un Trigger que vale true cuando el robot está en Utility.
  // .and(...) combina condiciones: "en Utility Y con LB apretado Y flecha arriba".
  // .whileTrue(cmd) = corre el comando mientras se cumpla y lo cancela al soltar.
  private void configureMotorTest(Tank tank, Elevator elevator) {
    Trigger test = RobotModeTriggers.utility();
    Trigger sinBumpers = driver.leftBumper().or(driver.rightBumper()).negate();
    test.and(sinBumpers).and(driver.dpadRight()).whileTrue(elevator.probar(TEST_VOLTS));
    test.and(sinBumpers).and(driver.dpadLeft()).whileTrue(elevator.probar(-TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.dpadRight()).whileTrue(elevator.probarMotor(0, TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.dpadLeft()).whileTrue(elevator.probarMotor(0, -TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.dpadRight()).whileTrue(elevator.probarMotor(1, TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.dpadLeft()).whileTrue(elevator.probarMotor(1, -TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.dpadUp()).whileTrue(tank.probarMotor(0, TEST_VOLTS));
    test.and(driver.leftBumper()).and(driver.dpadDown()).whileTrue(tank.probarMotor(1, TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.dpadUp()).whileTrue(tank.probarMotor(2, TEST_VOLTS));
    test.and(driver.rightBumper()).and(driver.dpadDown()).whileTrue(tank.probarMotor(3, TEST_VOLTS));
  }

  // setDefaultCommand = el comando que corre cuando nadie más usa el tanque (o sea, siempre en teleop).
  // Los sticks dan -1 (arriba) a +1 (abajo), por eso se usa el signo menos: arriba = avanzar.
  // Intake, solo en Teleop (en Utility los bumpers se usan para probar motores).
  // RB = agarrar mientras lo aprietas (al detectar el cubo baja solo a "sostener").
  // LB = soltar mientras lo aprietas, pero espera a que el elevador llegue.
  // X en modo Utility = probar el NEO del intake a 3 V.
  private void configureIntake(Intake intake, Elevator elevator) {
    Trigger teleop = RobotModeTriggers.teleop();
    teleop.and(driver.rightBumper()).whileTrue(intake.agarrar());
    // LB no suelta a ciegas: espera a que el elevador llegue a su altura (elevator.atGoal).
    // LB + View (antes Back) = soltar YA, por si el elevador se atora o se queda corto y nunca llega.
    // .or(...) = basta con que se cumpla UNA de las dos.
    teleop
        .and(driver.leftBumper())
        .whileTrue(intake.soltarCuando(elevator.atGoal.or(driver.view())));
    // X en Teleop: bajar el elevador a la altura de agarrar del piso.
    // (En modo Utility, X prueba el NEO del intake; por eso va separado por modo.)
    RobotModeTriggers.utility()
        .and(driver.x())
        .whileTrue(intake.probar(Constants.IntakeConstants.TEST_VOLTS));
  }

  private void configureTank(Tank tank) {
    tank.setDefaultCommand(tank.arcadeDrive(() -> -driver.getLeftY(), () -> -driver.getRightX()));
  }

  // onTrue(cmd) = arranca el comando UNA vez al apretar (no hay que dejarlo apretado).
  // whileTrue(cmd) = corre mientras está apretado.
  // Ejemplo: B → onTrue(goTo(MEDIO)): aprietas una vez y el elevador sube solo hasta 0.65 m.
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
        elevator.manual(() -> driver.getRightTrigger() - driver.getLeftTrigger()));

    driver.menu().onTrue(elevator.zero());
  }

  public CommandXboxController getDriver() {
    return driver;
  }
}
