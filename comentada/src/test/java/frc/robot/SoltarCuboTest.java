package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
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
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    CommandScheduler.getInstance().getActiveButtonLoop().clear();

    new Controller(
        new Elevator(elevador, ElevatorConfig.SIM),
        new Tank(new TankIOSim(), TankConfig.SIM),
        new Intake(intake));

    control = new XboxControllerSim(Controller.DRIVER_PORT);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(false);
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
    control.setBackButton(false);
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
  void lbMasBackSueltaSinEsperar() {
    control.setLeftBumperButton(true);
    ciclos(5);
    assertEquals(0.0, intake.volts, 1e-9);
    control.setBackButton(true);
    ciclos(3);
    assertEquals(IntakeConstants.OUTTAKE_VOLTS, intake.volts, 1e-9);
  }
}
