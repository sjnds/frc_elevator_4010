package frc.lib.mechanism;

import frc.lib.motor.MotorIO;
import frc.lib.motor.MotorInputs;
import frc.lib.safety.StallDetector;
import frc.lib.telemetry.MotorTelemetry;
import java.util.function.BooleanSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.telemetry.Telemetry;

/**
 * Rodillos que agarran y sueltan piezas: intake, garra de coral o de alga (Reefscape 2025),
 * alimentador de un lanzador.
 *
 * <p>Sabe que tiene la pieza por un sensor (beam break, sensor de distancia) si se le da uno, o por
 * corriente: mucha corriente con el rodillo casi quieto significa que la pieza lo frenó.
 */
public class RollerMechanism extends SubsystemBase {
  /** Voltajes y detección de pieza. Velocidades en rad/s del rodillo. */
  public record Config(
      String name,
      double intakeVolts,
      double ejectVolts,
      double holdVolts,
      double pieceCurrentAmps,
      double pieceMaxVelocity,
      double pieceTimeSeconds) {}

  private final MotorIO io;
  private final Config cfg;
  private final MotorInputs inputs;
  private final StallDetector pieceDetector;
  private final BooleanSupplier sensor;
  private boolean hasPiece = false;
  private boolean intaking = false;

  /** Verdadero mientras la garra tiene una pieza. */
  public final Trigger hasPieceTrigger = new Trigger(this::hasPiece);

  /** Rodillo que detecta la pieza por corriente. */
  public RollerMechanism(MotorIO io, Config cfg) {
    this(io, cfg, null);
  }

  /** Rodillo con sensor de pieza; si {@code sensor} es null, usa la corriente. */
  public RollerMechanism(MotorIO io, Config cfg, BooleanSupplier sensor) {
    this.io = io;
    this.cfg = cfg;
    this.sensor = sensor;
    this.inputs = new MotorInputs(io.motorCount());
    this.pieceDetector =
        new StallDetector(cfg.pieceCurrentAmps(), cfg.pieceMaxVelocity(), cfg.pieceTimeSeconds());
    setName(cfg.name());
    setDefaultCommand(
        run(() -> io.setVoltage(hasPiece ? cfg.holdVolts() : 0.0)).withName(cfg.name() + " sostener"));
  }

  /** Jala hacia adentro mientras esté activo; si ya tiene pieza, solo la sostiene. */
  public Command agarrar() {
    return startRun(
            () -> {
              intaking = true;
              pieceDetector.reset();
            },
            () -> io.setVoltage(hasPiece ? cfg.holdVolts() : cfg.intakeVolts()))
        .finallyDo(() -> intaking = false)
        .withName(cfg.name() + " agarrar");
  }

  /** Igual que {@link #agarrar()}, pero termina sola cuando ya tiene la pieza. */
  public Command agarrarHastaTener() {
    return agarrar().until(this::hasPiece).withName(cfg.name() + " agarrar hasta tener");
  }

  /** Empuja hacia afuera mientras esté activo y olvida la pieza. */
  public Command soltar() {
    return startRun(() -> hasPiece = false, () -> io.setVoltage(cfg.ejectVolts()))
        .withName(cfg.name() + " soltar");
  }

  /**
   * Sostiene la pieza hasta que {@code listo} sea verdadero y entonces la suelta. Una vez que empezó a
   * soltar ya no se detiene, aunque {@code listo} vuelva a ser falso.
   */
  public Command soltarCuando(BooleanSupplier listo) {
    return run(() -> io.setVoltage(hasPiece ? cfg.holdVolts() : 0.0))
        .until(listo)
        .andThen(soltar())
        .withName(cfg.name() + " soltar cuando este listo");
  }

  public Command probar(double volts) {
    return run(() -> io.setVoltage(volts)).finallyDo(io::stop).withName(cfg.name() + " prueba");
  }

  public boolean hasPiece() {
    return hasPiece;
  }

  public MotorInputs inputs() {
    return inputs;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    if (sensor != null) {
      hasPiece = sensor.getAsBoolean();
    } else if (intaking && pieceDetector.update(inputs.maxCurrentAmps(), inputs.velocity)) {
      hasPiece = true;
    }
    MotorTelemetry.log(cfg.name(), inputs);
    Telemetry.log(cfg.name() + "/Tiene pieza", hasPiece);
  }
}
