// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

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
import java.util.HashMap;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.telemetry.Telemetry;

/**
 * Arma el robot: crea los subsistemas (real o simulado), se los pasa a {@link Controller}
 * y ofrece los autónomos. No tiene botones ni lógica de mecanismos.
 */
public class RobotContainer {

  private final Elevator elevator;
  private final Tank tank;
  private final Intake intake;
  private final Controller controller;

  // [2027] Antes había un SendableChooser (el selector "Autonomo" de SmartDashboard). En 2027
  // SmartDashboard ya no existe: cada autónomo se registra como OpMode y la Driver Station muestra
  // la lista. Este mapa guarda "ID que regresa la Driver Station -> comando a correr".
  private final Map<Long, Command> autos = new HashMap<>();
  private Command defaultAuto = Commands.none();

  // PDP de CTRE (la placa con los breakers). WPILib la lee sin librerías extra.
  // En AdvantageScope o Elastic, "PDP" muestra la batería y la corriente de CADA canal: si un motor
  // del lado derecho marca 0 A mientras manejas, no le está llegando energía (breaker o cable).
  // [2027] Ahora hay que decir en qué bus CAN está (Constants.CAN_BUS) y el enum se escribe CTRE
  // (antes kCTRE): en 2027 WPILib quitó la "k" de los nombres de enums.
  private final PowerDistribution pdp =
      new PowerDistribution(Constants.CAN_BUS, 0, ModuleType.CTRE);

  // Constructor: decide REAL o SIMULACIÓN y arma todo.
  // RobotBase.isReal() es true en el Systemcore (antes la roboRIO) y false en la computadora ("Simulate Robot Code").
  // Ejemplo: en tu Mac usa ElevatorIOSim (física falsa); en el robot usa ElevatorIOSparkMax.
  // A esto se le llama "inyección de dependencias": el Elevator no sabe ni le importa cuál recibe.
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
  }

  // [2027] Antes: SmartDashboard.putData("PDP", pdp) una sola vez y el dashboard la actualizaba
  // solo. Ahora Telemetry.log() manda el valor de ESE momento, así que Robot.robotPeriodic() llama
  // este método cada 20 ms.
  public void logTelemetry() {
    Telemetry.log("PDP", pdp);
  }

  /** Dos SPARK MAX con el mismo ID en el CAN causan fallas raras: mejor tronar al arrancar. */
  // Revisa que ningún CAN ID se repita entre tanque y elevador. Dos SPARK con el mismo ID
  // causan fallas rarísimas, así que es mejor que el código truene al arrancar con un mensaje claro.
  // Ejemplo: si pones LEFT_ID = 3 en el elevador (ya lo usa el tanque), sale IllegalStateException.
  static void checkCanIds(ElevatorConfig e, TankConfig t, int intakeId) {
    if (t.usesCanId(e.leaderCanId()) || t.usesCanId(e.followerCanId())) {
      throw new IllegalStateException("El elevador y el tanque comparten un CAN ID. Revisa los configs.");
    }
    if (t.usesCanId(intakeId) || intakeId == e.leaderCanId() || intakeId == e.followerCanId()) {
      throw new IllegalStateException("El intake comparte CAN ID con otro motor: " + intakeId);
    }
  }

  // Registra cada autónomo como un OpMode de tipo AUTONOMOUS. Cada opción es un Command.
  // [2027] Antes llenaba un SendableChooser con setDefaultOption/addOption y lo publicaba en
  // SmartDashboard. Ahora addAuto() lo registra en la Driver Station y al final publishOpModes()
  // manda la lista completa. Ejemplo para agregar uno:
  //   addAuto("Girar", tank.arcadeDrive(() -> 0, () -> 0.5).withTimeout(1));
  private void configureAutos() {
    defaultAuto = Commands.none();
    addAuto("Nada", defaultAuto);
    addAuto("Avanzar 2 s", tank.driveForSeconds(0.4, 2.0));
    addAuto(
        "Elevador medio y abajo",
        Commands.sequence(
            elevator.goTo(ElevatorHeight.MEDIO),
            Commands.waitSeconds(1.0),
            elevator.goTo(ElevatorHeight.ABAJO)));
    addAuto(
        "Avanzar y subir elevador",
        Commands.sequence(tank.driveForSeconds(0.4, 1.5), elevator.goTo(ElevatorHeight.MEDIO)));
    addAuto(
        "Avanzar, subir y soltar cubo",
        Commands.sequence(
            tank.driveForSeconds(0.4, 1.5),
            elevator.goTo(ElevatorHeight.MEDIO),
            intake.soltar().withTimeout(1.0)));
    RobotState.publishOpModes();
  }

  // addOpMode() regresa un ID único; lo guardamos junto con su comando.
  // [2027] Es void a propósito: el compilador de WPILib 2027 marca como ERROR crear un Command y
  // no usarlo ("Commands must be used!"). Si addAuto regresara el comando y lo ignoráramos, no
  // compilaría.
  private void addAuto(String nombre, Command comando) {
    autos.put(RobotState.addOpMode(RobotMode.AUTONOMOUS, nombre), comando);
  }

  // Lo llama Robot.autonomousStart(): regresa el autónomo elegido en la Driver Station.
  // getOpModeId() puede dar 0 o un ID desconocido (nadie eligió nada): entonces corre "Nada".
  public Command getAutonomousCommand() {
    return autos.getOrDefault(RobotState.getOpModeId(), defaultAuto);
  }

  public Controller getController() {
    return controller;
  }
}
