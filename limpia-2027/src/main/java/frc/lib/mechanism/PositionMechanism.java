package frc.lib.mechanism;

import frc.lib.motor.MotorIO;
import frc.lib.motor.MotorInputs;
import frc.lib.safety.StallDetector;
import frc.lib.telemetry.MotorTelemetry;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;

/**
 * Mecanismo que va a posiciones con perfil trapezoidal + feedforward + PID: elevador, brazo,
 * muñeca, torreta. Es la generalización del elevador de ROBOT1.
 *
 * <p>Modos: PERFIL (va a un objetivo), MANUAL (palanca), PRUEBA (voltaje fijo, sin límites) y
 * FALLA (atasco detectado; motores apagados hasta {@link #resetFault()} o {@link #zero}).
 */
public class PositionMechanism extends SubsystemBase {
  public enum Mode {
    PERFIL,
    MANUAL,
    PRUEBA,
    FALLA
  }

  private static final double LOOP_SECONDS = 0.02;

  protected final MotorIO io;
  protected final PositionMechanismConfig cfg;
  protected final MotorInputs inputs;
  private final TrapezoidProfile.Constraints constraints;
  private final StallDetector stallDetector;

  private TrapezoidProfile.State setpoint;
  private TrapezoidProfile.State goal;
  private Mode mode = Mode.PERFIL;
  private double manualVolts = 0.0;

  /** Verdadero cuando la posición está dentro de la tolerancia del objetivo. */
  public final Trigger atGoal = new Trigger(this::isAtGoal);

  public PositionMechanism(MotorIO io, PositionMechanismConfig cfg) {
    this.io = io;
    this.cfg = cfg;
    this.inputs = new MotorInputs(io.motorCount());
    this.constraints = new TrapezoidProfile.Constraints(cfg.maxVelocity(), cfg.maxAcceleration());
    this.stallDetector =
        new StallDetector(cfg.stallCurrentAmps(), cfg.stallVelocity(), cfg.stallTimeSeconds(), LOOP_SECONDS);
    io.setSoftLimits(cfg.minPosition(), cfg.maxPosition());
    io.resetPosition(cfg.startPosition());
    inputs.position = cfg.startPosition();
    setpoint = new TrapezoidProfile.State(cfg.startPosition(), 0.0);
    goal = new TrapezoidProfile.State(cfg.startPosition(), 0.0);
    setName(cfg.name());
  }

  /** Va a una posición y termina cuando llega. */
  public Command goTo(double position) {
    return runOnce(() -> setGoal(position))
        .andThen(Commands.waitUntil(atGoal))
        .withName(cfg.name() + " a " + position);
  }

  /** Sigue una posición que cambia (por ejemplo, calculada por la visión). No termina sola. */
  public Command follow(DoubleSupplier position) {
    return run(() -> setGoal(position.getAsDouble())).withName(cfg.name() + " sigue");
  }

  /** Control con palanca: -1 a 1 se convierte en ±manualMaxVolts, más lo necesario para sostener. */
  public Command manual(DoubleSupplier percent) {
    return runEnd(
            () -> {
              if (mode == Mode.FALLA) {
                return;
              }
              mode = Mode.MANUAL;
              manualVolts = MathUtil.applyDeadband(percent.getAsDouble(), 0.1) * cfg.manualMaxVolts();
            },
            this::holdCurrentPosition)
        .withName(cfg.name() + " manual");
  }

  /** Voltaje fijo a todos los motores, sin límites suaves. Solo para pruebas en el taller. */
  public Command probar(double volts) {
    return testCommand(() -> io.setVoltage(volts), cfg.name() + " prueba " + volts + " V");
  }

  /** Voltaje fijo a un solo motor (0 = líder). Sirve para ver si un motor o su cable falla. */
  public Command probarMotor(int index, double volts) {
    return testCommand(
        () -> io.setSingleMotorVoltage(index, volts), cfg.name() + " prueba motor " + index);
  }

  private Command testCommand(Runnable action, String name) {
    return startRun(
            () -> {
              mode = Mode.PRUEBA;
              io.setSoftLimitsEnabled(false);
            },
            action)
        .finallyDo(
            () -> {
              io.stop();
              io.setSoftLimitsEnabled(true);
              resetProfileTo(inputs.position);
              mode = Mode.PERFIL;
            })
        .withName(name);
  }

  /** Dice que el mecanismo está en esta posición (por ejemplo, abajo del todo) y sale de FALLA. */
  public Command zero(double position) {
    return runOnce(
            () -> {
              io.resetPosition(position);
              inputs.position = position;
              resetProfileTo(position);
              stallDetector.reset();
              mode = Mode.PERFIL;
            })
        .ignoringDisable(true)
        .withName(cfg.name() + " zero");
  }

  /** zero en la posición mínima. */
  public Command zero() {
    return zero(cfg.minPosition());
  }

  /** Sale de FALLA y se queda donde está. */
  public Command resetFault() {
    return runOnce(
            () -> {
              stallDetector.reset();
              mode = Mode.PERFIL;
              resetProfileTo(inputs.position);
            })
        .ignoringDisable(true)
        .withName(cfg.name() + " quitar falla");
  }

  public double getPosition() {
    return inputs.position;
  }

  public double getVelocity() {
    return inputs.velocity;
  }

  public double getGoal() {
    return goal.position;
  }

  public Mode getMode() {
    return mode;
  }

  public boolean isAtGoal() {
    return Math.abs(inputs.position - goal.position) < cfg.tolerance();
  }

  public PositionMechanismConfig config() {
    return cfg;
  }

  public MotorInputs inputs() {
    return inputs;
  }

  protected void setGoal(double position) {
    if (mode == Mode.FALLA) {
      return;
    }
    goal = new TrapezoidProfile.State(cfg.clamp(position), 0.0);
    mode = Mode.PERFIL;
  }

  private void holdCurrentPosition() {
    if (mode != Mode.FALLA) {
      resetProfileTo(inputs.position);
      mode = Mode.PERFIL;
    }
  }

  private void resetProfileTo(double position) {
    setpoint = new TrapezoidProfile.State(position, 0.0);
    goal = new TrapezoidProfile.State(cfg.clamp(position), 0.0);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    if (RobotState.isDisabled()) {
      resetProfileTo(inputs.position);
      if (mode == Mode.MANUAL) {
        mode = Mode.PERFIL;
      }
    }

    boolean stalled = stallDetector.update(inputs.maxCurrentAmps(), inputs.velocity);
    if (stalled && mode != Mode.FALLA && mode != Mode.PRUEBA) {
      mode = Mode.FALLA;
      DriverStationErrors.reportWarning(
          String.format(
              "%s atascado: %.0f A sin moverse. Motores apagados; haz zero o quita la falla.",
              cfg.name(), inputs.maxCurrentAmps()),
          false);
    }

    switch (mode) {
      case PERFIL -> {
        double previousVelocity = setpoint.velocity;
        var sample = TrapezoidProfile.generate(constraints, setpoint, goal).sampleAt(LOOP_SECONDS);
        setpoint = new TrapezoidProfile.State(sample.position, sample.velocity);
        double acceleration = (setpoint.velocity - previousVelocity) / LOOP_SECONDS;
        io.setPosition(
            setpoint.position,
            cfg.feedforwardVolts(setpoint.position, setpoint.velocity, acceleration));
      }
      case MANUAL -> io.setVoltage(manualVolts + cfg.gravityVolts(inputs.position));
      case PRUEBA -> {}
      case FALLA -> io.stop();
    }

    String p = cfg.name();
    MotorTelemetry.log(p, inputs);
    Telemetry.log(p + "/Objetivo", goal.position);
    Telemetry.log(p + "/Setpoint perfil", setpoint.position);
    Telemetry.log(p + "/Modo", mode.name());
    Telemetry.log(p + "/En objetivo", isAtGoal());
  }
}
