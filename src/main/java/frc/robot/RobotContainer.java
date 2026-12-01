// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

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
import frc.robot.subsystems.tanque.Tank;
import frc.robot.subsystems.tanque.TankConfig;
import frc.robot.subsystems.tanque.TankIOSim;
import frc.robot.subsystems.tanque.TankIOSparkMax;

/**
 * Arma el robot: crea los subsistemas (real o simulado), se los pasa a {@link Controller}
 * y ofrece los autónomos. No tiene botones ni lógica de mecanismos.
 */
public class RobotContainer {

  private final Elevator elevator;
  private final Tank tank;
  private final Controller controller;
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  public RobotContainer() {
    boolean real = RobotBase.isReal();
    ElevatorConfig elevatorCfg = real ? ElevatorConfig.REAL : ElevatorConfig.SIM;
    TankConfig tankCfg = real ? TankConfig.REAL : TankConfig.SIM;
    checkCanIds(elevatorCfg, tankCfg);

    elevator =
        new Elevator(
            real ? new ElevatorIOSparkMax(elevatorCfg) : new ElevatorIOSim(elevatorCfg),
            elevatorCfg);
    tank = new Tank(real ? new TankIOSparkMax(tankCfg) : new TankIOSim(), tankCfg);
    controller = new Controller(elevator, tank);

    configureAutos();
  }

  /** Dos SPARK MAX con el mismo ID en el CAN causan fallas raras: mejor tronar al arrancar. */
  static void checkCanIds(ElevatorConfig e, TankConfig t) {
    if (t.usesCanId(e.leaderCanId()) || t.usesCanId(e.followerCanId())) {
      throw new IllegalStateException("El elevador y el tanque comparten un CAN ID. Revisa los configs.");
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
    SmartDashboard.putData("Autonomo", autoChooser);
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  public Controller getController() {
    return controller;
  }
}
