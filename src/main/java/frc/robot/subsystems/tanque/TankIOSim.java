package frc.robot.subsystems.tanque;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim.KitbotGearing;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim.KitbotMotor;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim.KitbotWheelSize;

/** Tanque simulado con la física de WPILib (kitbot de 2 CIM por lado). */
public class TankIOSim implements TankIO {

  private final DifferentialDrivetrainSim sim =
      DifferentialDrivetrainSim.createKitbotSim(
          KitbotMotor.kDualCIMPerSide, KitbotGearing.k10p71, KitbotWheelSize.kSixInch, null);

  private double leftVolts = 0.0;
  private double rightVolts = 0.0;

  @Override
  public void updateInputs(TankIOInputs inputs) {
    sim.setInputs(leftVolts, rightVolts);
    sim.update(0.02);
    inputs.leftAppliedVolts = leftVolts;
    inputs.rightAppliedVolts = rightVolts;
    inputs.leftCurrentAmps = sim.getLeftCurrentDrawAmps();
    inputs.rightCurrentAmps = sim.getRightCurrentDrawAmps();
    inputs.leftPositionMeters = sim.getLeftPositionMeters();
    inputs.rightPositionMeters = sim.getRightPositionMeters();
    inputs.motorVolts = new double[] {leftVolts, leftVolts, rightVolts, rightVolts};
  }

  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    this.leftVolts = MathUtil.clamp(leftVolts, -12.0, 12.0);
    this.rightVolts = MathUtil.clamp(rightVolts, -12.0, 12.0);
  }

  /** En simulación no hay motores separados: se mueve el lado de ese motor. */
  @Override
  public void setMotorVoltage(int indice, double volts) {
    setVoltage(indice < 2 ? volts : 0.0, indice >= 2 ? volts : 0.0);
  }
}
