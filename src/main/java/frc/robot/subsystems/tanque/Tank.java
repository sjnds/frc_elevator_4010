package frc.robot.subsystems.tanque;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;

/** Subsistema del tanque: solo lógica de manejo; el hardware está detrás de {@link TankIO}. */
public class Tank extends SubsystemBase {

  private final TankIO io;
  private final TankConfig cfg;
  private final TankIO.TankIOInputs inputs = new TankIO.TankIOInputs();

  public Tank(TankIO io, TankConfig cfg) {
    this.io = io;
    this.cfg = cfg;
  }

  /** Manejo arcade: un stick para avanzar, otro para girar. Es el comando por defecto. */
  public Command arcadeDrive(DoubleSupplier forward, DoubleSupplier turn) {
    return run(() -> {
          double x = MathUtil.applyDeadband(forward.getAsDouble(), cfg.deadband());
          double z = MathUtil.applyDeadband(turn.getAsDouble(), cfg.deadband()) * cfg.turnScale();
          var speeds = DifferentialDrive.arcadeDriveIK(x, z, true);
          io.setVoltage(speeds.left * cfg.maxDriveVolts(), speeds.right * cfg.maxDriveVolts());
        })
        .finallyDo(io::stop)
        .withName("Tanque arcade");
  }

  /** Avanzar recto un tiempo (para autónomo sencillo). */
  public Command driveForSeconds(double percent, double seconds) {
    double volts = MathUtil.clamp(percent, -1, 1) * cfg.maxDriveVolts();
    return run(() -> io.setVoltage(volts, volts))
        .withTimeout(seconds)
        .finallyDo(io::stop)
        .withName("Tanque avanzar");
  }

  /** Modo Test: mueve solo UN motor (0 izq adelante, 1 izq atrás, 2 der adelante, 3 der atrás). */
  public Command probarMotor(int indice, double volts) {
    return run(() -> io.setMotorVoltage(indice, volts))
        .finallyDo(io::stop)
        .withName("Probar " + cfg.motores()[indice].nombre());
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    SmartDashboard.putNumber("Tanque/Volts izq", inputs.leftAppliedVolts);
    SmartDashboard.putNumber("Tanque/Volts der", inputs.rightAppliedVolts);
    SmartDashboard.putNumber("Tanque/Corriente izq (A)", inputs.leftCurrentAmps);
    SmartDashboard.putNumber("Tanque/Corriente der (A)", inputs.rightCurrentAmps);
    SmartDashboard.putNumber("Tanque/Distancia izq (m)", inputs.leftPositionMeters);
    SmartDashboard.putNumber("Tanque/Distancia der (m)", inputs.rightPositionMeters);
    TankMotor[] motores = cfg.motores();
    for (int i = 0; i < motores.length; i++) {
      String n = "Tanque/" + motores[i].nombre() + " (ID " + motores[i].canId() + ")/";
      SmartDashboard.putNumber(n + "Volts", inputs.motorVolts[i]);
      SmartDashboard.putNumber(n + "Amperes", inputs.motorAmps[i]);
      SmartDashboard.putBoolean(n + "Falla", inputs.motorFalla[i]);
      SmartDashboard.putBoolean(n + "Contesta por CAN", inputs.motorConfigOk[i]);
    }
  }
}
