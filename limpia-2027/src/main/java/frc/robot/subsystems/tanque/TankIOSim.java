package frc.robot.subsystems.tanque;

import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotGearing;
import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotMotor;
import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotWheelSize;
import org.wpilib.simulation.DifferentialDrivetrainSim;

public class TankIOSim implements TankIO {
  private final DifferentialDrivetrainSim sim =
      DifferentialDrivetrainSim.createKitbotSim(
          KitbotMotor.DUAL_CIM_PER_SIDE, KitbotGearing.RATIO_10P71, KitbotWheelSize.SIX_INCH, null);

  private double leftVolts = 0.0;
  private double rightVolts = 0.0;

  @Override
  public void updateInputs(TankIOInputs inputs) {
    sim.setInputs(leftVolts, rightVolts);
    sim.update(0.02);
    inputs.leftAppliedVolts = leftVolts;
    inputs.rightAppliedVolts = rightVolts;
    inputs.leftCurrentAmps = Math.abs(sim.getLeftMotorCurrent());
    inputs.rightCurrentAmps = Math.abs(sim.getRightMotorCurrent());
    inputs.leftPositionMeters = sim.getLeftPosition();
    inputs.rightPositionMeters = sim.getRightPosition();
    inputs.motorVolts = new double[] {leftVolts, leftVolts, rightVolts, rightVolts};
  }

  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    this.leftVolts = Math.clamp(leftVolts, -12.0, 12.0);
    this.rightVolts = Math.clamp(rightVolts, -12.0, 12.0);
  }

  @Override
  public void setMotorVoltage(int indice, double volts) {
    setVoltage(indice < 2 ? volts : 0.0, indice >= 2 ? volts : 0.0);
  }
}
