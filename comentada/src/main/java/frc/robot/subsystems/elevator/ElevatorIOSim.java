package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

/**
 * IO simulado: física de WPILib. Permite probar TODO el código en la Mac con
 * "WPILib: Simulate Robot Code", sin robot y sin Driver Station.
 */
public class ElevatorIOSim implements ElevatorIO {

  private static final double LOOP_SECONDS = 0.02;
  private static final double CARRIAGE_MASS_KG = 7.0; // estimado por fotos (carro + viga de madera)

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
            DCMotor.getNEO(2),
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
    double position = sim.getPositionMeters() - offsetMeters;
    if (closedLoop) {
      appliedVolts = pid.calculate(position, setpointMeters) + feedforwardVolts;
    }
    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_SECONDS);

    inputs.positionMeters = sim.getPositionMeters() - offsetMeters;
    inputs.velocityMps = sim.getVelocityMetersPerSecond();
    inputs.appliedVolts = appliedVolts;
    inputs.leaderCurrentAmps = sim.getCurrentDrawAmps() / 2.0;
    inputs.followerCurrentAmps = sim.getCurrentDrawAmps() / 2.0;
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
    offsetMeters = sim.getPositionMeters() - positionMeters;
  }
}
