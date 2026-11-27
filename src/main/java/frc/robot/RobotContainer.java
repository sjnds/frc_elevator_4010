// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorComand;
import frc.robot.subsystems.elevator.ElevatorIOHardware;
import frc.robot.subsystems.elevator.ElevatorManualComand;
import frc.robot.subsystems.elevator.Elevator_constants;

public class RobotContainer {

  private final CommandXboxController driver = new CommandXboxController(0);
  private final Elevator elevator = new Elevator(new ElevatorIOHardware());

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    // Alturas fijas
    driver.a().onTrue(new ElevatorComand(elevator, Elevator_constants.POSITION_BOTTOM));
    driver.b().onTrue(new ElevatorComand(elevator, Elevator_constants.POSITION_MIDDLE));
    driver.y().onTrue(new ElevatorComand(elevator, Elevator_constants.POSITION_TOP));

    // Manual: mantener LB y mover el stick izquierdo (arriba = subir)
    driver
        .leftBumper()
        .whileTrue(new ElevatorManualComand(elevator, () -> -driver.getLeftY()));

    // Re-zerear (solo con el elevador abajo). Funciona incluso deshabilitado.
    driver.start().onTrue(Commands.runOnce(elevator::zeroEncoder, elevator).ignoringDisable(true));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
