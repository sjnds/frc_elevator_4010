package frc.robot.subsystems.elevator;

import frc.robot.Constants.ElevatorConstants;

public enum ElevatorHeight {
  ABAJO(ElevatorConstants.HEIGHT_LOW_METERS),
  PISO(ElevatorConstants.HEIGHT_FLOOR_PICKUP_METERS),
  MEDIO(ElevatorConstants.HEIGHT_MID_METERS),
  ARRIBA(ElevatorConstants.HEIGHT_HIGH_METERS);

  public final double meters;

  ElevatorHeight(double meters) {
    this.meters = meters;
  }
}
