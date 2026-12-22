package frc.robot.subsystems.tanque;

import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;

/** Subsistema del tanque: solo lógica de manejo; el hardware está detrás de {@link TankIO}. */
public class Tank extends SubsystemBase {

  private final TankIO io;
  private final TankConfig cfg;
  private final TankIO.TankIOInputs inputs = new TankIO.TankIOInputs();

  // Constructor: recibe el IO (real o simulado) y la configuración del tanque.
  public Tank(TankIO io, TankConfig cfg) {
    this.io = io;
    this.cfg = cfg;
  }

  /** Manejo arcade: un stick para avanzar, otro para girar. Es el comando por defecto. */
  // Manejo "arcade": un número para avanzar y otro para girar.
  // arcadeDriveIK los convierte en velocidad de cada lado: izquierda = avance - giro,
  // derecha = avance + giro (giro positivo = a la izquierda). Ejemplo sin cuadrados: avanzar 0.5
  // y girar 0.2 → izquierda 0.3, derecha 0.7 (avanza curveando a la izquierda). El true eleva
  // al cuadrado: movimientos chicos del stick = más finos. Al final se multiplica por MAX_DRIVE_VOLTS.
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
  // Avanza recto un tiempo. Ejemplo: driveForSeconds(0.4, 2.0) = 40 % durante 2 s (autónomo sencillo).
  public Command driveForSeconds(double percent, double seconds) {
    double volts = Math.clamp(percent, -1, 1) * cfg.maxDriveVolts();
    return run(() -> io.setVoltage(volts, volts))
        .withTimeout(seconds)
        .finallyDo(io::stop)
        .withName("Tanque avanzar");
  }

  /** Modo Utility: mueve solo UN motor (0 izq adelante, 1 izq atrás, 2 der adelante, 3 der atrás). */
  // Modo Utility (antes Test): mueve UN motor (0 = ID 1, 1 = ID 2, 2 = ID 3, 3 = ID 4) para encontrar cuál falla.
  public Command probarMotor(int indice, double volts) {
    return run(() -> io.setMotorVoltage(indice, volts))
        .finallyDo(io::stop)
        .withName("Probar " + cfg.motores()[indice].nombre());
  }

  // Cada 20 ms: lee sensores y publica volts, amperes, fallas y "Contesta por CAN" de cada motor.
  // [2027] Telemetry.log() reemplaza a SmartDashboard.putNumber()/putBoolean(). Los datos se ven
  // en AdvantageScope o Elastic con los mismos nombres ("Tanque/...").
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
