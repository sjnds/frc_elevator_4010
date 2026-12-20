package frc.lib.motor;

/** Lo que se lee de un grupo de motores en cada ciclo, en unidades del mecanismo. */
public class MotorInputs {
  /** Metros o radianes. */
  public double position = 0.0;
  /** Metros/s o radianes/s. */
  public double velocity = 0.0;
  public double appliedVolts = 0.0;
  public double maxTempCelsius = 0.0;

  /** Una entrada por motor: líder primero, luego seguidores. */
  public final double[] currentAmps;
  public final boolean[] connected;
  public final boolean[] fault;

  public MotorInputs(int motorCount) {
    currentAmps = new double[motorCount];
    connected = new boolean[motorCount];
    fault = new boolean[motorCount];
    java.util.Arrays.fill(connected, true);
  }

  public int motorCount() {
    return currentAmps.length;
  }

  /** Corriente del motor más cargado; sirve para detectar atascos. */
  public double maxCurrentAmps() {
    double max = 0.0;
    for (double a : currentAmps) {
      max = Math.max(max, Math.abs(a));
    }
    return max;
  }

  public double totalCurrentAmps() {
    double total = 0.0;
    for (double a : currentAmps) {
      total += Math.abs(a);
    }
    return total;
  }

  public boolean allConnected() {
    for (boolean c : connected) {
      if (!c) {
        return false;
      }
    }
    return true;
  }

  public boolean anyFault() {
    for (boolean f : fault) {
      if (f) {
        return true;
      }
    }
    return false;
  }
}
