package frc.robot.subsystems.elevator;

import frc.robot.Constants.ElevatorConstants;

/**
 * Alturas con nombre para los botones. Un {@code enum} es una lista fija de opciones:
 * {@code ElevatorHeight.MEDIO} es más claro que escribir 0.55 en todos lados.
 *
 * <p>Ejemplo: agregar una altura "CARGA" de 0.30 m = agregar la línea {@code CARGA(0.30),}.
 */
public enum ElevatorHeight {
  ABAJO(ElevatorConstants.HEIGHT_LOW_METERS),
  PISO(ElevatorConstants.HEIGHT_FLOOR_PICKUP_METERS),
  MEDIO(ElevatorConstants.HEIGHT_MID_METERS),
  ARRIBA(ElevatorConstants.HEIGHT_HIGH_METERS);

  /** Altura en metros desde el fondo del recorrido. */
  public final double meters;

  ElevatorHeight(double meters) {
    this.meters = meters;
  }
}
