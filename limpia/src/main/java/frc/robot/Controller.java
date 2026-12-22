package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorHeight;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.tanque.Tank;

public class Controller {
  public static final int DRIVER_PORT = Constants.DRIVER_CONTROLLER_PORT;
  private static final double TRIGGER_THRESHOLD = 0.1;
  private static final double TEST_VOLTS = Constants.TankConstants.TEST_VOLTS;

  private final CommandXboxController driver = new CommandXboxController(DRIVER_PORT);

  public Controller(Elevator elevator, Tank tank, Intake intake) {
    configureTank(tank);
    configureElevator(elevator);
    configureMotorTest(tank, elevator);
    configureIntake(intake, elevator);
  }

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

  private void configureIntake(Intake intake, Elevator elevator) {
    Trigger teleop = RobotModeTriggers.teleop();
    teleop.and(driver.rightBumper()).whileTrue(intake.agarrar());
    teleop
        .and(driver.leftBumper())
        .whileTrue(intake.soltarCuando(elevator.atGoal.or(driver.back())));

    RobotModeTriggers.test()
        .and(driver.x())
        .whileTrue(intake.probar(Constants.IntakeConstants.TEST_VOLTS));
  }

  private void configureTank(Tank tank) {
    tank.setDefaultCommand(tank.arcadeDrive(() -> -driver.getLeftY(), () -> -driver.getRightX()));
  }

  private void configureElevator(Elevator elevator) {
    driver.a().onTrue(elevator.goTo(ElevatorHeight.ABAJO));
    driver.b().onTrue(elevator.goTo(ElevatorHeight.MEDIO));
    driver.y().onTrue(elevator.goTo(ElevatorHeight.ARRIBA));
    RobotModeTriggers.teleop().and(driver.x()).onTrue(elevator.goTo(ElevatorHeight.PISO));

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
