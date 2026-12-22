package frc.robot.subsystems.intake;

import frc.robot.Constants.IntakeConstants;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.DCMotorSim;

/** Intake simulado: un NEO moviendo ruedas ligeras (física de WPILib). */
public class IntakeIOSim implements IntakeIO {

  private static final DCMotor NEO = DCMotor.getNeo(1);
  // 0.0005 kg·m² = inercia aproximada de las 4 ruedas verdes y sus bandas.
  // [2027] LinearSystemId.createDCMotorSystem() ahora se llama
  // Models.angularPositionFromPhysicalConstants() (mismos datos: motor, inercia, reducción), y
  // DCMotor.getNEO() se escribe getNeo().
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
    // [2027] Las unidades salieron del nombre: getCurrentDrawAmps() -> getMotorCurrent() (amperes)
    // y getAngularVelocity() da rad/s, así que lo convertimos a RPM.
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
