package frc.lib.mechanism;

import frc.lib.motor.MotorIO;
import frc.lib.motor.MotorInputs;
import frc.lib.telemetry.MotorTelemetry;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.telemetry.Telemetry;

/**
 * Mecanismo que mantiene una velocidad: volante de lanzador, rodillos de un shooter. Usa
 * feedforward kS + kV + PID. La velocidad va en rad/s del mecanismo; hay ayudas para RPM.
 */
public class VelocityMechanism extends SubsystemBase {
  /** Ganancias y tolerancia de un mecanismo de velocidad. */
  public record Config(String name, double kS, double kV, double toleranceRadPerSec) {
    public Config {
      if (toleranceRadPerSec <= 0) {
        throw new IllegalArgumentException(name + ": la tolerancia debe ser > 0");
      }
    }
  }

  private final MotorIO io;
  private final Config cfg;
  private final MotorInputs inputs;
  private double target = 0.0;
  private boolean running = false;

  /** Verdadero cuando ya está girando a la velocidad pedida. */
  public final Trigger atSpeed = new Trigger(this::isAtSpeed);

  public VelocityMechanism(MotorIO io, Config cfg) {
    this.io = io;
    this.cfg = cfg;
    this.inputs = new MotorInputs(io.motorCount());
    setName(cfg.name());
    setDefaultCommand(run(this::stopNow).withName(cfg.name() + " quieto"));
  }

  public static double rpm(double rpm) {
    return UnitConversions.rotationsPerMinuteToRadiansPerSecond(rpm);
  }

  /** Gira a esta velocidad (rad/s) mientras el comando esté activo; al terminar, se detiene. */
  public Command runAt(double radPerSec) {
    return runAt(() -> radPerSec);
  }

  public Command runAt(DoubleSupplier radPerSec) {
    return runEnd(
            () -> {
              running = true;
              target = radPerSec.getAsDouble();
            },
            this::stopNow)
        .withName(cfg.name() + " girar");
  }

  public Command probar(double volts) {
    return runEnd(() -> io.setVoltage(volts), this::stopNow).withName(cfg.name() + " prueba");
  }

  private void stopNow() {
    running = false;
    target = 0.0;
    io.stop();
  }

  public boolean isAtSpeed() {
    return running && Math.abs(inputs.velocity - target) < cfg.toleranceRadPerSec();
  }

  public double getVelocity() {
    return inputs.velocity;
  }

  public MotorInputs inputs() {
    return inputs;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    if (running) {
      io.setVelocity(target, cfg.kS() * Math.signum(target) + cfg.kV() * target);
    }
    MotorTelemetry.log(cfg.name(), inputs);
    Telemetry.log(cfg.name() + "/Objetivo (rad/s)", target);
    Telemetry.log(cfg.name() + "/RPM", UnitConversions.radiansPerSecondToRotationsPerMinute(inputs.velocity));
    Telemetry.log(cfg.name() + "/A velocidad", isAtSpeed());
  }
}
