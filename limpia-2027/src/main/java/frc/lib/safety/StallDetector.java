package frc.lib.safety;

/**
 * Detecta un motor que jala mucha corriente sin moverse durante un tiempo. Sirve para dos cosas:
 * apagar un mecanismo atascado (elevador) y saber que una garra ya tiene la pieza (intake).
 *
 * <p>Cuenta ciclos en vez de leer el reloj, así se comporta igual en el robot, en simulación y en
 * pruebas.
 */
public class StallDetector {
  private final double currentAmps;
  private final double maxVelocity;
  private final int cyclesNeeded;
  private int cycles = 0;

  /**
   * @param currentAmps corriente a partir de la cual se considera esfuerzo alto
   * @param maxVelocity velocidad (en unidades del mecanismo) por debajo de la cual "no se mueve"
   * @param timeSeconds cuánto tiempo seguido debe pasar
   * @param loopSeconds periodo del ciclo, normalmente 0.02
   */
  public StallDetector(double currentAmps, double maxVelocity, double timeSeconds, double loopSeconds) {
    if (currentAmps <= 0 || maxVelocity < 0 || timeSeconds < 0 || loopSeconds <= 0) {
      throw new IllegalArgumentException("StallDetector: valores inválidos");
    }
    this.currentAmps = currentAmps;
    this.maxVelocity = maxVelocity;
    this.cyclesNeeded = Math.max(1, (int) Math.ceil(timeSeconds / loopSeconds - 1e-9));
  }

  public StallDetector(double currentAmps, double maxVelocity, double timeSeconds) {
    this(currentAmps, maxVelocity, timeSeconds, 0.02);
  }

  /** Llamar una vez por ciclo. Regresa true cuando ya lleva el tiempo configurado atascado. */
  public boolean update(double measuredCurrentAmps, double measuredVelocity) {
    boolean stalling =
        Math.abs(measuredCurrentAmps) > currentAmps && Math.abs(measuredVelocity) < maxVelocity;
    cycles = stalling ? cycles + 1 : 0;
    return cycles >= cyclesNeeded;
  }

  public void reset() {
    cycles = 0;
  }
}
