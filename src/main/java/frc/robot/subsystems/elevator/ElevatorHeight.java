package frc.robot.subsystems.elevator;

/** Alturas con nombre. Agregar una nueva es agregar una línea. TODO: ajusta los metros. */
public enum ElevatorHeight {
  ABAJO(0.0),
  MEDIO(0.55),
  ARRIBA(1.10);

  public final double meters;

  ElevatorHeight(double meters) {
    this.meters = meters;
  }
}
