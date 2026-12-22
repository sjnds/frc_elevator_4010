package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.simulation.XboxControllerSim;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorHeight;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.tanque.Tank;
import frc.robot.subsystems.tanque.TankConfig;
import frc.robot.subsystems.tanque.TankIOSim;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** LB no debe soltar el cubo hasta que el elevador llegue. Usa los botones de verdad, simulados. */
class SoltarCuboTest {

  /** Elevador falso: la prueba decide a mano a qué altura está. */
  private static class ElevadorFalso implements ElevatorIO {
    double altura = 0.0;

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
      inputs.positionMeters = altura;
    }

    @Override
    public void setPositionSetpoint(double positionMeters, double feedforwardVolts) {}

    @Override
    public void setVoltage(double volts) {}

    @Override
    public void stop() {}

    @Override
    public void resetPosition(double positionMeters) {
      altura = positionMeters;
    }
  }

  /** Intake falso: recuerda el último voltaje que le pidieron. */
  private static class IntakeFalso implements IntakeIO {
    double volts = 0.0;

    @Override
    public void updateInputs(IntakeIOInputs inputs) {}

    @Override
    public void setVoltage(double volts) {
      this.volts = volts;
    }
  }

  private final ElevadorFalso elevador = new ElevadorFalso();
  private final IntakeFalso intake = new IntakeFalso();
  private XboxControllerSim control;

  @BeforeEach
  void preparar() {
    HAL.initialize();
    RobotState.observeUserProgramStarting(); // [2027] sin esto el modo Teleop no se activa
    TelemetryRegistry.registerBackend("/", new DiscardTelemetryBackend());
    SimHooks.pauseTiming();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    CommandScheduler.getInstance().getActiveButtonLoop().clear();

    new Controller(
        new Elevator(elevador, ElevatorConfig.SIM),
        new Tank(new TankIOSim(), TankConfig.SIM),
        new Intake(intake));

    DriverStationSim.resetData();
    control = new XboxControllerSim(Controller.DRIVER_PORT);
    control.setButtonsMaximumIndex(32); // [2027] el simulador ignora botones que no "existen"
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    ciclos(2);
    // El piloto aprieta Y: el objetivo pasa a ARRIBA, pero el elevador falso sigue abajo.
    control.setYButton(true);
    ciclos(2);
    control.setYButton(false);
    ciclos(2);
  }

  @AfterEach
  void limpiar() {
    control.setLeftBumperButton(false);
    control.setViewButton(false);
    DriverStationSim.setEnabled(false);
    ciclos(1);
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    CommandScheduler.getInstance().getActiveButtonLoop().clear();
    SimHooks.resumeTiming();
  }

  private void ciclos(int cuantos) {
    for (int i = 0; i < cuantos; i++) {
      DriverStationSim.notifyNewData();
      CommandScheduler.getInstance().run();
    }
  }

  @Test
  void lbEsperaYSueltaAlLlegar() {
    control.setLeftBumperButton(true);
    ciclos(10);
    assertEquals(0.0, intake.volts, 1e-9, "soltó con el elevador abajo");

    elevador.altura = ElevatorHeight.ARRIBA.meters;
    ciclos(3);
    assertEquals(IntakeConstants.OUTTAKE_VOLTS, intake.volts, 1e-9);

    // Ya empezó a soltar: un brinco del elevador no lo detiene.
    elevador.altura = ElevatorHeight.ARRIBA.meters - 0.05;
    ciclos(3);
    assertEquals(IntakeConstants.OUTTAKE_VOLTS, intake.volts, 1e-9);

    control.setLeftBumperButton(false);
    ciclos(3);
    assertEquals(0.0, intake.volts, 1e-9, "al soltar LB se deben apagar las ruedas");
  }

  @Test
  void siQuitaElDedoAntesNoSuelta() {
    control.setLeftBumperButton(true);
    ciclos(5);
    control.setLeftBumperButton(false);
    ciclos(2);
    elevador.altura = ElevatorHeight.ARRIBA.meters;
    ciclos(5);
    assertEquals(0.0, intake.volts, 1e-9);
  }

  @Test
  void lbMasViewSueltaSinEsperar() {
    control.setLeftBumperButton(true);
    ciclos(5);
    assertEquals(0.0, intake.volts, 1e-9);
    control.setViewButton(true);
    ciclos(3);
    assertEquals(IntakeConstants.OUTTAKE_VOLTS, intake.volts, 1e-9);
  }
}
