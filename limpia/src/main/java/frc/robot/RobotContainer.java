package frc.robot;

import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorHeight;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.ElevatorIOSparkMax;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOSparkMax;
import frc.robot.subsystems.tanque.Tank;
import frc.robot.subsystems.tanque.TankConfig;
import frc.robot.subsystems.tanque.TankIOSim;
import frc.robot.subsystems.tanque.TankIOSparkMax;

public class RobotContainer {
  private final Elevator elevator;
  private final Tank tank;
  private final Intake intake;
  private final Controller controller;
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  private final PowerDistribution pdp = new PowerDistribution(0, ModuleType.kCTRE);

  public RobotContainer() {
    boolean real = RobotBase.isReal();
    ElevatorConfig elevatorCfg = real ? ElevatorConfig.REAL : ElevatorConfig.SIM;
    TankConfig tankCfg = real ? TankConfig.REAL : TankConfig.SIM;
    checkCanIds(elevatorCfg, tankCfg, Constants.IntakeConstants.CAN_ID);

    elevator =
        new Elevator(
            real ? new ElevatorIOSparkMax(elevatorCfg) : new ElevatorIOSim(elevatorCfg),
            elevatorCfg);
    tank = new Tank(real ? new TankIOSparkMax(tankCfg) : new TankIOSim(), tankCfg);
    intake = new Intake(real ? new IntakeIOSparkMax() : new IntakeIOSim());
    controller = new Controller(elevator, tank, intake);

    configureAutos();
    SmartDashboard.putData("PDP", pdp);
  }

  static void checkCanIds(ElevatorConfig e, TankConfig t, int intakeId) {
    if (t.usesCanId(e.leaderCanId()) || t.usesCanId(e.followerCanId())) {
      throw new IllegalStateException("El elevador y el tanque comparten un CAN ID. Revisa los configs.");
    }
    if (t.usesCanId(intakeId) || intakeId == e.leaderCanId() || intakeId == e.followerCanId()) {
      throw new IllegalStateException("El intake comparte CAN ID con otro motor: " + intakeId);
    }
  }

  private void configureAutos() {
    autoChooser.setDefaultOption("Nada", Commands.none());
    autoChooser.addOption("Avanzar 2 s", tank.driveForSeconds(0.4, 2.0));
    autoChooser.addOption(
        "Elevador medio y abajo",
        Commands.sequence(
            elevator.goTo(ElevatorHeight.MEDIO),
            Commands.waitSeconds(1.0),
            elevator.goTo(ElevatorHeight.ABAJO)));
    autoChooser.addOption(
        "Avanzar y subir elevador",
        Commands.sequence(tank.driveForSeconds(0.4, 1.5), elevator.goTo(ElevatorHeight.MEDIO)));
    autoChooser.addOption(
        "Avanzar, subir y soltar cubo",
        Commands.sequence(
            tank.driveForSeconds(0.4, 1.5),
            elevator.goTo(ElevatorHeight.MEDIO),
            intake.soltar().withTimeout(1.0)));
    SmartDashboard.putData("Autonomo", autoChooser);
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  public Controller getController() {
    return controller;
  }
}
