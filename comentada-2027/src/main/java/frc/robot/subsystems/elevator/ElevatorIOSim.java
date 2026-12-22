package frc.robot.subsystems.elevator;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

/**
 * IO simulado: física de WPILib. Permite probar TODO el código en la Mac con
 * "WPILib: Simulate Robot Code", sin robot y sin Driver Station.
 */
public class ElevatorIOSim implements ElevatorIO {

  private static final double LOOP_SECONDS = 0.02;
  private static final double CARRIAGE_MASS_KG = 10.2; // carro + viga (~7 kg) + intake (3.2 kg)

  private final ElevatorSim sim;
  private final PIDController pid; // imita el PID del SPARK MAX (aquí en volts)
  private final ElevatorConfig cfg;

  private boolean closedLoop = false;
  private double setpointMeters = 0.0;
  private double feedforwardVolts = 0.0;
  private double appliedVolts = 0.0;
  private double offsetMeters = 0.0;

  public ElevatorIOSim(ElevatorConfig cfg) {
    this.cfg = cfg;
    sim =
        new ElevatorSim(
            DCMotor.getNeo(2),
            cfg.gearRatio(),
            CARRIAGE_MASS_KG,
            cfg.drumDiameterMeters() / 2.0 * cfg.stageMultiplier(),
            cfg.minHeightMeters(),
            cfg.maxHeightMeters(),
            true,
            cfg.minHeightMeters());
    pid = new PIDController(cfg.kP(), cfg.kI(), cfg.kD());
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    double position = sim.getPosition() - offsetMeters;
    if (closedLoop) {
      appliedVolts = pid.calculate(position, setpointMeters) + feedforwardVolts;
    }
    appliedVolts = Math.clamp(appliedVolts, -12.0, 12.0);
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_SECONDS);

    inputs.positionMeters = sim.getPosition() - offsetMeters;
    inputs.velocityMps = sim.getVelocity();
    inputs.appliedVolts = appliedVolts;
    // [2027] getPositionMeters()/getVelocityMetersPerSecond()/getCurrentDrawAmps() ahora son
    // getPosition()/getVelocity()/getMotorCurrent(): las unidades (metros, m/s, A) no cambiaron,
    // solo se quitaron del nombre. Math.abs porque la corriente del motor puede salir negativa.
    inputs.leaderCurrentAmps = Math.abs(sim.getMotorCurrent()) / 2.0;
    inputs.followerCurrentAmps = Math.abs(sim.getMotorCurrent()) / 2.0;
    inputs.leaderTempCelsius = 25.0;
  }

  @Override
  public void setPositionSetpoint(double positionMeters, double feedforwardVolts) {
    closedLoop = true;
    setpointMeters = cfg.clampHeight(positionMeters);
    this.feedforwardVolts = feedforwardVolts;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }

  @Override
  public void resetPosition(double positionMeters) {
    offsetMeters = sim.getPosition() - positionMeters;
  }
}
