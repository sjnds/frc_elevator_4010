package frc.robot.subsystems.tanque;

import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotGearing;
import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotMotor;
import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotWheelSize;
import org.wpilib.simulation.DifferentialDrivetrainSim;

/** Tanque simulado con la física de WPILib (kitbot de 2 CIM por lado). */
public class TankIOSim implements TankIO {

  // [2027] Los enums cambiaron de nombre: kDualCIMPerSide -> DUAL_CIM_PER_SIDE,
  // k10p71 -> RATIO_10P71, kSixInch -> SIX_INCH. Y getLeftCurrentDrawAmps() ahora es
  // getLeftMotorCurrent(), getLeftPositionMeters() ahora es getLeftPosition().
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

  /** En simulación no hay motores separados: se mueve el lado de ese motor. */
  @Override
  public void setMotorVoltage(int indice, double volts) {
    setVoltage(indice < 2 ? volts : 0.0, indice >= 2 ? volts : 0.0);
  }
}
