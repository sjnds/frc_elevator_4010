package frc.robot.subsystems.intake;

import frc.robot.Constants.IntakeConstants;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.DCMotorSim;

public class IntakeIOSim implements IntakeIO {
  private static final DCMotor NEO = DCMotor.getNeo(1);

  private final DCMotorSim sim =
      new DCMotorSim(
          Models.angularPositionFromPhysicalConstants(NEO, 0.0005, IntakeConstants.GEAR_RATIO),
          NEO);
  private double volts = 0.0;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    sim.setInputVoltage(volts);
    sim.update(0.02);
    inputs.appliedVolts = volts;
    inputs.currentAmps = Math.abs(sim.getMotorCurrent());
    inputs.velocityRpm =
        UnitConversions.radiansPerSecondToRotationsPerMinute(sim.getAngularVelocity())
            * IntakeConstants.GEAR_RATIO;
  }

  @Override
  public void setVoltage(double volts) {
    this.volts = Math.clamp(volts, -12.0, 12.0);
  }
}
