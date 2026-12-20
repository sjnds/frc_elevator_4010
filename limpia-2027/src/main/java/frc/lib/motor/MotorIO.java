package frc.lib.motor;

/**
 * Un motor (o grupo líder + seguidores) visto desde un mecanismo, sin importar la marca.
 *
 * <p>Todas las posiciones y velocidades van en unidades del mecanismo (metros o radianes). Hay una
 * versión real por marca (por ejemplo {@code SparkMaxMotorIO}) y una simulada ({@code SimMotorIO}).
 */
public interface MotorIO {
  /** Lee sensores y aplica la salida del ciclo. Se llama una vez por ciclo, desde periodic(). */
  void updateInputs(MotorInputs inputs);

  void setVoltage(double volts);

  /** Lleva el mecanismo a una posición con PID, sumando un voltaje de feedforward. */
  void setPosition(double position, double feedforwardVolts);

  /** Mantiene una velocidad con PID, sumando un voltaje de feedforward. */
  void setVelocity(double velocity, double feedforwardVolts);

  /** Dice que el mecanismo está ahora en esta posición (por ejemplo, al hacer zero). */
  void resetPosition(double position);

  int motorCount();

  /** Mueve solo un motor del grupo (0 = líder) y deja los demás en 0 V. Sirve para diagnosticar. */
  default void setSingleMotorVoltage(int index, double volts) {
    setVoltage(volts);
  }

  /** Límites suaves en unidades del mecanismo; fuera de ellos no se deja empujar hacia afuera. */
  default void setSoftLimits(double min, double max) {}

  default void setSoftLimitsEnabled(boolean enabled) {}

  default void stop() {
    setVoltage(0.0);
  }
}
