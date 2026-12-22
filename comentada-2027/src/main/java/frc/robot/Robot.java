// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.TimedRobot;

// QUÉ ES: la clase que WPILib arranca. TimedRobot llama a sus métodos cada 20 ms (50 veces por
// segundo). El Driver Station decide el modo: Disabled, Autonomous, Teleop o Utility.
// CÓMO PIENSA: cada modo tiene ...Start() (una vez al entrar), ...Periodic() (cada 20 ms) y
// ...End() (una vez al salir). Casi todo el trabajo lo hace el CommandScheduler.
// [2027] Antes (2026) se llamaban ...Init() y ...Exit(), y el modo Utility se llamaba Test.
// Los paquetes también cambiaron: edu.wpi.first.wpilibj... ahora es org.wpilib...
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
  // [2027] Después mandamos los datos de la PDP (Telemetry no se actualiza solo: hay que llamar
  // Telemetry.log() cada ciclo con el valor nuevo).
  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
    m_robotContainer.logTelemetry();
  }

  @Override
  public void disabledStart() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledEnd() {}

  // Al entrar a Autonomous: pide el autónomo elegido y lo arranca.
  // [2027] El autónomo ya no se elige en el dashboard: se elige en la lista de OpModes de la
  // Driver Station 2027 (ver configureAutos() en RobotContainer).
  @Override
  public void autonomousStart() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousEnd() {}

  // Al entrar a Teleop: cancela el autónomo para que no siga corriendo mientras manejas.
  @Override
  public void teleopStart() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopEnd() {}

  // Al entrar a Utility (antes "Test"): cancela todo. En Utility funcionan las pruebas de motores
  // (ver Controller).
  @Override
  public void utilityStart() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void utilityPeriodic() {}

  @Override
  public void utilityEnd() {}
}
