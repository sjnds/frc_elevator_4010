// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

// QUÉ ES: la clase que WPILib arranca. TimedRobot llama a sus métodos cada 20 ms (50 veces por
// segundo). El Driver Station decide el modo: Disabled, Autonomous, Teleop o Test.
// CÓMO PIENSA: cada modo tiene ...Init() (una vez al entrar), ...Periodic() (cada 20 ms) y
// ...Exit() (una vez al salir). Casi todo el trabajo lo hace el CommandScheduler.
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  // Constructor: se ejecuta UNA vez al prender el robot. Aquí se crea RobotContainer, que a su vez
  // crea el tanque, el elevador y los botones.
  public Robot() {
    m_robotContainer = new RobotContainer();
  }

  // Cada 20 ms, en TODOS los modos. CommandScheduler.run() hace todo:
  // 1) lee botones, 2) arranca/termina comandos, 3) llama periodic() de cada subsistema.
  // Ejemplo: si aprietas A, en el siguiente run() empieza el comando "Elevador a ABAJO".
  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  // Al entrar a Autonomous: pide el autónomo elegido en el dashboard ("Autonomo") y lo arranca.
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  // Al entrar a Teleop: cancela el autónomo para que no siga corriendo mientras manejas.
  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  // Al entrar a Test: cancela todo. En Test funcionan las pruebas de motores (ver Controller).
  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}
