package frc.robot.subsystems.intake;

import frc.robot.Constants.IntakeConstants;
import java.util.function.BooleanSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.telemetry.Telemetry;

/**
 * Intake: las ruedas verdes del carro que agarran cubos de 15 × 15 × 15 cm.
 *
 * <p>No lleva PID: unas ruedas que agarran solo necesitan voltaje (más voltaje = más fuerza).
 * Lo "inteligente" es saber si ya tiene el cubo: cuando el cubo se mete, las ruedas se frenan y
 * la corriente sube. Si la corriente pasa PIECE_CURRENT_AMPS durante PIECE_TIME_SECONDS, el
 * código dice "tengo pieza" y baja a HOLD_VOLTS para apretarlo sin quemar el NEO.
 */
public class Intake extends SubsystemBase {

  private final IntakeIO io;
  private final IntakeIO.IntakeIOInputs inputs = new IntakeIO.IntakeIOInputs();
  // [2027] DebounceType.kRising ahora se escribe RISING.
  private final Debouncer pieceDebouncer =
      new Debouncer(IntakeConstants.PIECE_TIME_SECONDS, Debouncer.DebounceType.RISING);
  private boolean hasPiece = false;
  private boolean intaking = false;

  /** true cuando el intake tiene un cubo. Ejemplo: tienePieza.onTrue(elevator.goTo(MEDIO)). */
  public final Trigger tienePieza = new Trigger(() -> hasPiece);

  public Intake(IntakeIO io) {
    this.io = io;
    // Comando por defecto: si tiene cubo lo aprieta suave; si no, ruedas apagadas.
    setDefaultCommand(
        run(() -> io.setVoltage(hasPiece ? IntakeConstants.HOLD_VOLTS : 0.0))
            .withName("Intake sostener"));
  }

  // Agarrar: gira hacia adentro mientras dejes apretado el botón. Si detecta el cubo, se queda
  // apretándolo con HOLD_VOLTS aunque sigas apretando (así no se calienta el NEO).
  // Ejemplo de uso en autónomo: intake.agarrar().until(intake.tienePieza)
  public Command agarrar() {
    return startRun(
            () -> intaking = true,
            () -> io.setVoltage(hasPiece ? IntakeConstants.HOLD_VOLTS : IntakeConstants.INTAKE_VOLTS))
        .finallyDo(() -> intaking = false)
        .withName("Intake agarrar");
  }

  // Soltar: gira hacia afuera mientras dejes apretado el botón y olvida que tenía cubo.
  public Command soltar() {
    return startRun(() -> hasPiece = false, () -> io.setVoltage(IntakeConstants.OUTTAKE_VOLTS))
        .withName("Intake soltar");
  }

  // Soltar con permiso: mientras listo sea false, sigue sosteniendo el cubo. En cuanto es true,
  // suelta, y ya no se detiene aunque el elevador se mueva un poco al salir el cubo.
  // Si quitas el dedo antes de que esté listo, el cubo se queda en el intake.
  // Ejemplo: intake.soltarCuando(elevator.atGoal). Idea tomada del robot 2025 de 2910.
  public Command soltarCuando(BooleanSupplier listo) {
    return run(() -> io.setVoltage(hasPiece ? IntakeConstants.HOLD_VOLTS : 0.0))
        .until(listo)
        .andThen(soltar())
        .withName("Intake soltar cuando este listo");
  }

  // Modo Utility (antes Test): voltaje directo para ver si el NEO gira y hacia dónde.
  public Command probar(double volts) {
    return run(() -> io.setVoltage(volts)).finallyDo(io::stop).withName("Intake prueba");
  }

  public boolean hasPiece() {
    return hasPiece;
  }

  // Cada 20 ms: lee el motor, detecta el cubo y publica todo en AdvantageScope o Elastic.
  // [2027] Telemetry.log() reemplaza a SmartDashboard.putNumber()/putBoolean().
  @Override
  public void periodic() {
    io.updateInputs(inputs);
    boolean atorado =
        intaking
            && inputs.currentAmps > IntakeConstants.PIECE_CURRENT_AMPS
            && Math.abs(inputs.velocityRpm) < IntakeConstants.PIECE_MAX_RPM;
    if (pieceDebouncer.calculate(atorado)) {
      hasPiece = true;
    }
    Telemetry.log("Intake/Tiene pieza", hasPiece);
    Telemetry.log("Intake/Volts", inputs.appliedVolts);
    Telemetry.log("Intake/Amperes", inputs.currentAmps);
    Telemetry.log("Intake/RPM", inputs.velocityRpm);
    // Velocidad de la orilla de la rueda (m/s) = RPM del NEO / reducción × π × diámetro / 60.
    Telemetry.log(
        "Intake/Velocidad rueda (m/s)",
        inputs.velocityRpm / IntakeConstants.GEAR_RATIO
            * Math.PI * IntakeConstants.WHEEL_DIAMETER_METERS / 60.0);
    Telemetry.log("Intake/Temp (C)", inputs.tempCelsius);
    Telemetry.log("Intake/NEO contesta por CAN", inputs.configOk);
  }
}
