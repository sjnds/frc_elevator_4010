package frc.lib.motor;

/** Ganancias PID en volts por unidad de error del mecanismo. */
public record PidGains(double kP, double kI, double kD) {
  public static final PidGains ZERO = new PidGains(0.0, 0.0, 0.0);

  public static PidGains p(double kP) {
    return new PidGains(kP, 0.0, 0.0);
  }
}
