package frc.robot.subsystems.tanque;

import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;

public class Tank extends SubsystemBase {
  private final TankIO io;
  private final TankConfig cfg;
  private final TankIO.TankIOInputs inputs = new TankIO.TankIOInputs();

  public Tank(TankIO io, TankConfig cfg) {
    this.io = io;
    this.cfg = cfg;
  }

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

  public Command driveForSeconds(double percent, double seconds) {
    double volts = Math.clamp(percent, -1, 1) * cfg.maxDriveVolts();
    return run(() -> io.setVoltage(volts, volts))
        .withTimeout(seconds)
        .finallyDo(io::stop)
        .withName("Tanque avanzar");
  }

  public Command probarMotor(int indice, double volts) {
    return run(() -> io.setMotorVoltage(indice, volts))
        .finallyDo(io::stop)
        .withName("Probar " + cfg.motores()[indice].nombre());
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Telemetry.log("Tanque/Volts izq", inputs.leftAppliedVolts);
    Telemetry.log("Tanque/Volts der", inputs.rightAppliedVolts);
    Telemetry.log("Tanque/Corriente izq (A)", inputs.leftCurrentAmps);
    Telemetry.log("Tanque/Corriente der (A)", inputs.rightCurrentAmps);
    Telemetry.log("Tanque/Distancia izq (m)", inputs.leftPositionMeters);
    Telemetry.log("Tanque/Distancia der (m)", inputs.rightPositionMeters);
    TankMotor[] motores = cfg.motores();
    for (int i = 0; i < motores.length; i++) {
      String n = "Tanque/" + motores[i].nombre() + " (ID " + motores[i].canId() + ")/";
      Telemetry.log(n + "Volts", inputs.motorVolts[i]);
      Telemetry.log(n + "Amperes", inputs.motorAmps[i]);
      Telemetry.log(n + "Falla", inputs.motorFalla[i]);
      Telemetry.log(n + "Contesta por CAN", inputs.motorConfigOk[i]);
    }
  }
}
