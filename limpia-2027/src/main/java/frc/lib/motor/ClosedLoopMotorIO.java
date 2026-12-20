package frc.lib.motor;

import org.wpilib.math.controller.PIDController;

/**
 * Base para cualquier {@link MotorIO}: calcula el PID en el controlador principal (como ya hacía el
 * elevador de ROBOT1), aplica límites suaves y recorta a ±12 V. Cada marca solo implementa cómo
 * leer sensores y cómo mandar voltaje.
 */
public abstract class ClosedLoopMotorIO implements MotorIO {
  private enum Mode {
    VOLTAGE,
    POSITION,
    VELOCITY,
    SINGLE
  }

  public static final double MAX_VOLTS = 12.0;

  protected final MotorConfig config;
  private final PIDController pid;
  private final double[] output;

  private Mode mode = Mode.VOLTAGE;
  private double openLoopVolts = 0.0;
  private double target = 0.0;
  private double feedforwardVolts = 0.0;
  private int singleIndex = 0;

  private boolean limitsEnabled = true;
  private double minLimit = Double.NEGATIVE_INFINITY;
  private double maxLimit = Double.POSITIVE_INFINITY;

  protected ClosedLoopMotorIO(MotorConfig config, PidGains gains) {
    this.config = config;
    this.pid = new PIDController(gains.kP(), gains.kI(), gains.kD());
    this.output = new double[config.motorCount()];
  }

  /** Llena posición, velocidad, corriente, temperatura, conexión y fallas. */
  protected abstract void readSensors(MotorInputs inputs);

  /** Manda un voltaje a cada motor (índice 0 = líder). Ya viene recortado y con límites. */
  protected abstract void writeVoltages(double[] volts);

  @Override
  public final void updateInputs(MotorInputs inputs) {
    readSensors(inputs);
    double volts =
        switch (mode) {
          case VOLTAGE, SINGLE -> openLoopVolts;
          case POSITION -> pid.calculate(inputs.position, target) + feedforwardVolts;
          case VELOCITY -> pid.calculate(inputs.velocity, target) + feedforwardVolts;
        };
    volts = applyLimits(Math.clamp(volts, -MAX_VOLTS, MAX_VOLTS), inputs.position);
    for (int i = 0; i < output.length; i++) {
      output[i] = (mode == Mode.SINGLE && i != singleIndex) ? 0.0 : volts;
    }
    writeVoltages(output);
  }

  private double applyLimits(double volts, double position) {
    if (!limitsEnabled) {
      return volts;
    }
    if (position >= maxLimit && volts > 0) {
      return 0.0;
    }
    if (position <= minLimit && volts < 0) {
      return 0.0;
    }
    return volts;
  }

  @Override
  public void setVoltage(double volts) {
    mode = Mode.VOLTAGE;
    openLoopVolts = volts;
  }

  @Override
  public void setSingleMotorVoltage(int index, double volts) {
    if (index < 0 || index >= output.length) {
      throw new IllegalArgumentException(config.name() + " no tiene motor " + index);
    }
    mode = Mode.SINGLE;
    singleIndex = index;
    openLoopVolts = volts;
  }

  @Override
  public void setPosition(double position, double feedforwardVolts) {
    if (mode != Mode.POSITION) {
      pid.reset();
    }
    mode = Mode.POSITION;
    target = Math.clamp(position, minLimit, maxLimit);
    this.feedforwardVolts = feedforwardVolts;
  }

  @Override
  public void setVelocity(double velocity, double feedforwardVolts) {
    if (mode != Mode.VELOCITY) {
      pid.reset();
    }
    mode = Mode.VELOCITY;
    target = velocity;
    this.feedforwardVolts = feedforwardVolts;
  }

  @Override
  public void setSoftLimits(double min, double max) {
    if (max <= min) {
      throw new IllegalArgumentException(config.name() + ": el límite máximo debe ser mayor");
    }
    minLimit = min;
    maxLimit = max;
  }

  @Override
  public void setSoftLimitsEnabled(boolean enabled) {
    limitsEnabled = enabled;
  }

  @Override
  public int motorCount() {
    return config.motorCount();
  }

  public MotorConfig config() {
    return config;
  }
}
