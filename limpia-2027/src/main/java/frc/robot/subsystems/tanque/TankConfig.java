package frc.robot.subsystems.tanque;

import frc.robot.Constants.TankConstants;

public record TankConfig(
    TankMotor izqAdelante,
    TankMotor izqAtras,
    TankMotor derAdelante,
    TankMotor derAtras,
    boolean brushed,
    int currentLimitAmps,
    double maxDriveVolts,
    double turnScale,
    double deadband) {
  public TankConfig {
    TankMotor[] m = {izqAdelante, izqAtras, derAdelante, derAtras};
    for (int i = 0; i < m.length; i++) {
      for (int j = i + 1; j < m.length; j++) {
        if (m[i].canId() == m[j].canId()) {
          throw new IllegalArgumentException("CAN ID repetido en el tanque: " + m[i].canId());
        }
      }
    }
    if (maxDriveVolts <= 0 || maxDriveVolts > 12) {
      throw new IllegalArgumentException("maxDriveVolts debe estar entre 0 y 12");
    }
    if (turnScale <= 0 || turnScale > 1) {
      throw new IllegalArgumentException("turnScale debe estar entre 0 y 1");
    }
  }

  public TankMotor[] motores() {
    return new TankMotor[] {izqAdelante, izqAtras, derAdelante, derAtras};
  }

  public boolean usesCanId(int id) {
    for (TankMotor m : motores()) {
      if (m.canId() == id) {
        return true;
      }
    }
    return false;
  }

  public static final TankConfig REAL =
      new TankConfig(
          new TankMotor("Izq adelante", TankConstants.LEFT_FRONT_ID, TankConstants.LEFT_FRONT_INVERTED),
          new TankMotor("Izq atras", TankConstants.LEFT_BACK_ID, TankConstants.LEFT_BACK_INVERTED),
          new TankMotor("Der adelante", TankConstants.RIGHT_FRONT_ID, TankConstants.RIGHT_FRONT_INVERTED),
          new TankMotor("Der atras", TankConstants.RIGHT_BACK_ID, TankConstants.RIGHT_BACK_INVERTED),
          TankConstants.BRUSHED,
          TankConstants.CURRENT_LIMIT_AMPS,
          TankConstants.MAX_DRIVE_VOLTS,
          TankConstants.TURN_SCALE,
          TankConstants.DEADBAND);

  public static final TankConfig SIM = REAL;
}
