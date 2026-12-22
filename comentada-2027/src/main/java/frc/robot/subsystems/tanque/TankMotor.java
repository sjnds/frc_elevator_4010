package frc.robot.subsystems.tanque;

/** Un motor del tanque: nombre para el dashboard, su CAN ID y si va invertido. */
public record TankMotor(String nombre, int canId, boolean invertido) {
  public TankMotor {
    if (canId < 1 || canId > 62) {
      throw new IllegalArgumentException("CAN ID fuera de rango (1-62): " + canId);
    }
  }
}
