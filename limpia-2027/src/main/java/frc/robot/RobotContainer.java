package frc.robot;

import frc.lib.motor.MotorIO;
import frc.lib.motor.PidGains;
import frc.lib.motor.rev.SparkMaxMotorIO;
import frc.lib.motor.sim.SimMotorIO;
import frc.lib.motor.sim.SimPlants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorHeight;
import frc.robot.subsystems.intake.Intake;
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
import org.wpilib.math.system.DCMotor;
import org.wpilib.telemetry.Telemetry;

public class RobotContainer {
  private static final double ELEVATOR_SIM_MASS_KG = 10.2;
  private final Elevator elevator;
  private final Tank tank;
  private final Intake intake;
  private final Controller controller;
  private final Map<Long, Command> autos = new HashMap<>();
  private Command defaultAuto = Commands.none();

  private final PowerDistribution pdp =
      new PowerDistribution(Constants.CAN_BUS, 0, ModuleType.CTRE);

  public RobotContainer() {
    boolean real = RobotBase.isReal();
    ElevatorConfig elevatorCfg = real ? ElevatorConfig.REAL : ElevatorConfig.SIM;
    TankConfig tankCfg = real ? TankConfig.REAL : TankConfig.SIM;
    checkCanIds(elevatorCfg, tankCfg, Constants.IntakeConstants.CAN_ID);

    elevator = new Elevator(real ? elevatorReal(elevatorCfg) : elevatorSim(elevatorCfg), elevatorCfg);
    tank = new Tank(real ? new TankIOSparkMax(tankCfg) : new TankIOSim(), tankCfg);
    intake = new Intake(real ? intakeReal() : intakeSim());
    controller = new Controller(elevator, tank, intake);

    configureAutos();
  }

  public void logTelemetry() {
    Telemetry.log("PDP", pdp);
  }

  private static MotorIO elevatorReal(ElevatorConfig cfg) {
    return new SparkMaxMotorIO(Constants.CAN_BUS, cfg.motorConfig(), cfg.pidGains());
  }

  private static MotorIO elevatorSim(ElevatorConfig cfg) {
    return new SimMotorIO(
        cfg.motorConfig(),
        cfg.pidGains(),
        SimPlants.elevator(
            DCMotor.getNeo(2),
            cfg.gearRatio(),
            ELEVATOR_SIM_MASS_KG,
            cfg.drumDiameterMeters() / 2.0 * cfg.stageMultiplier(),
            cfg.minHeightMeters(),
            cfg.maxHeightMeters(),
            cfg.minHeightMeters()));
  }

  private static MotorIO intakeReal() {
    return new SparkMaxMotorIO(Constants.CAN_BUS, Intake.MOTOR, PidGains.ZERO);
  }

  private static MotorIO intakeSim() {
    return new SimMotorIO(
        Intake.MOTOR,
        PidGains.ZERO,
        SimPlants.roller(DCMotor.getNeo(1), Constants.IntakeConstants.GEAR_RATIO, 0.0005));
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

  private void addAuto(String nombre, Command comando) {
    autos.put(RobotState.addOpMode(RobotMode.AUTONOMOUS, nombre), comando);
  }

  public Command getAutonomousCommand() {
    return autos.getOrDefault(RobotState.getOpModeId(), defaultAuto);
  }

  public Controller getController() {
    return controller;
  }
}
