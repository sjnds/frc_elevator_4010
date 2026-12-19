package frc.lib;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;

/**
 * Ayuda para pruebas: robot habilitado en simulación y un reloj detenido que avanza exactamente
 * 20 ms por ciclo, para que los timeouts y la física coincidan.
 */
public final class SimHarness {
  private SimHarness() {}

  public static void setUp() {
    HAL.initialize();
    TelemetryRegistry.registerBackend("/", new DiscardTelemetryBackend());
    SimHooks.pauseTiming();
    DriverStationSim.resetData();
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  public static void tearDown() {
    SimHooks.resumeTiming();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  public static void schedule(Command command) {
    CommandScheduler.getInstance().schedule(command);
  }

  /** Un ciclo: avanza el reloj simulado 20 ms y corre el scheduler. */
  public static void step() {
    SimHooks.stepTiming(0.02);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().run();
  }

  /** Corre el scheduler (y con él cada periodic) durante tantos segundos. */
  public static void runFor(double seconds) {
    int cycles = (int) Math.round(seconds / 0.02);
    for (int i = 0; i < cycles; i++) {
      step();
    }
  }

  /** Corre hasta que la condición se cumpla o se acabe el tiempo; regresa los segundos usados. */
  public static double runUntil(java.util.function.BooleanSupplier done, double maxSeconds) {
    int max = (int) Math.round(maxSeconds / 0.02);
    for (int i = 0; i < max; i++) {
      if (done.getAsBoolean()) {
        return i * 0.02;
      }
      step();
    }
    return done.getAsBoolean() ? maxSeconds : Double.NaN;
  }
}
