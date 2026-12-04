package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.IntakeConstants;

/** Intake simulado: un NEO moviendo ruedas ligeras (física de WPILib). */
public class IntakeIOSim implements IntakeIO {

  private static final DCMotor NEO = DCMotor.getNEO(1);
  // 0.0005 kg·m² = inercia aproximada de las 4 ruedas verdes y sus bandas.
  private final DCMotorSim sim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(NEO, 0.0005, IntakeConstants.GEAR_RATIO), NEO);
  private double volts = 0.0;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    sim.setInputVoltage(volts);
    sim.update(0.02);
    inputs.appliedVolts = volts;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.velocityRpm = sim.getAngularVelocityRPM() * IntakeConstants.GEAR_RATIO;
  }

  @Override
  public void setVoltage(double volts) {
    this.volts = MathUtil.clamp(volts, -12.0, 12.0);
  }
}
