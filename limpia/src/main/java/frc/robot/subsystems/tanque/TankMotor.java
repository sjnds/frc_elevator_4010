package frc.robot.subsystems.tanque;

public record TankMotor(String nombre, int canId, boolean invertido) {
  public TankMotor {
    if (canId < 1 || canId > 62) {
      throw new IllegalArgumentException("CAN ID fuera de rango (1-62): " + canId);
    }
  }
}
