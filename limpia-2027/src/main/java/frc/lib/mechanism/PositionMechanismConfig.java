package frc.lib.mechanism;

/**
 * Todo lo que define un mecanismo que va a posiciones: elevador, brazo, muñeca, torreta.
 *
 * <p>Las unidades son las del {@link frc.lib.motor.MotorConfig}: metros para un elevador, radianes
 * para un brazo (0 = horizontal, positivo hacia arriba, ajustable con {@code cosineOffsetRad}).
 * Se arma con {@link #builder(String)}.
 */
public record PositionMechanismConfig(
    String name,
    double minPosition,
    double maxPosition,
    double startPosition,
    double maxVelocity,
    double maxAcceleration,
    double tolerance,
    double kS,
    double kG,
    double kV,
    double kA,
    Gravity gravity,
    double cosineOffsetRad,
    double manualMaxVolts,
    double stallCurrentAmps,
    double stallVelocity,
    double stallTimeSeconds) {

  public PositionMechanismConfig {
    if (maxPosition <= minPosition) {
      throw new IllegalArgumentException(name + ": maxPosition debe ser mayor que minPosition");
    }
    if (startPosition < minPosition || startPosition > maxPosition) {
      throw new IllegalArgumentException(name + ": startPosition fuera de los límites");
    }
    if (maxVelocity <= 0 || maxAcceleration <= 0) {
      throw new IllegalArgumentException(name + ": velocidad y aceleración máximas deben ser > 0");
    }
    if (tolerance <= 0) {
      throw new IllegalArgumentException(name + ": la tolerancia debe ser > 0");
    }
    if (manualMaxVolts < 0 || manualMaxVolts > 12) {
      throw new IllegalArgumentException(name + ": manualMaxVolts va de 0 a 12");
    }
  }

  public double clamp(double position) {
    return Math.clamp(position, minPosition, maxPosition);
  }

  /** Voltaje necesario para sostener el mecanismo contra la gravedad en esta posición. */
  public double gravityVolts(double position) {
    return switch (gravity) {
      case NONE -> 0.0;
      case CONSTANT -> kG;
      case COSINE -> kG * Math.cos(position + cosineOffsetRad);
    };
  }

  /** Feedforward completo: fricción + gravedad + velocidad + aceleración. */
  public double feedforwardVolts(double position, double velocity, double acceleration) {
    return kS * Math.signum(velocity) + gravityVolts(position) + kV * velocity + kA * acceleration;
  }

  public static Builder builder(String name) {
    return new Builder(name);
  }

  /** Arma un config paso a paso; los valores que no pongas quedan en un default seguro. */
  public static final class Builder {
    private final String name;
    private double min = 0.0;
    private double max = 1.0;
    private Double start = null;
    private double maxVel = 1.0;
    private double maxAccel = 2.0;
    private double tolerance = 0.02;
    private double kS = 0.0;
    private double kG = 0.0;
    private double kV = 0.0;
    private double kA = 0.0;
    private Gravity gravity = Gravity.NONE;
    private double cosineOffset = 0.0;
    private double manualMaxVolts = 4.0;
    private double stallAmps = Double.POSITIVE_INFINITY;
    private double stallVelocity = 0.02;
    private double stallTime = 0.5;

    private Builder(String name) {
      this.name = name;
    }

    /** Límites del recorrido. */
    public Builder limits(double min, double max) {
      this.min = min;
      this.max = max;
      return this;
    }

    /** Dónde está el mecanismo al prender el robot. Si no se pone, es el mínimo. */
    public Builder startAt(double start) {
      this.start = start;
      return this;
    }

    /** Velocidad y aceleración máximas del perfil trapezoidal. */
    public Builder motion(double maxVelocity, double maxAcceleration) {
      this.maxVel = maxVelocity;
      this.maxAccel = maxAcceleration;
      return this;
    }

    public Builder tolerance(double tolerance) {
      this.tolerance = tolerance;
      return this;
    }

    public Builder feedforward(double kS, double kG, double kV, double kA) {
      this.kS = kS;
      this.kG = kG;
      this.kV = kV;
      this.kA = kA;
      return this;
    }

    public Builder gravity(Gravity gravity) {
      this.gravity = gravity;
      return this;
    }

    /** Para brazos: ángulo real cuando la posición medida es 0. */
    public Builder cosineOffset(double radians) {
      this.cosineOffset = radians;
      return this;
    }

    public Builder manualMaxVolts(double volts) {
      this.manualMaxVolts = volts;
      return this;
    }

    /** Apaga el mecanismo si supera esta corriente sin moverse durante este tiempo. */
    public Builder stall(double currentAmps, double velocity, double timeSeconds) {
      this.stallAmps = currentAmps;
      this.stallVelocity = velocity;
      this.stallTime = timeSeconds;
      return this;
    }

    public PositionMechanismConfig build() {
      return new PositionMechanismConfig(
          name, min, max, start == null ? min : start, maxVel, maxAccel, tolerance, kS, kG, kV,
          kA, gravity, cosineOffset, manualMaxVolts, stallAmps, stallVelocity, stallTime);
    }
  }
}
