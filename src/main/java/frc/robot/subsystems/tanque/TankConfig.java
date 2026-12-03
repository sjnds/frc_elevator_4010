package frc.robot.subsystems.tanque;

/**
 * Configuración INMUTABLE del tanque (chasis diferencial, 2 motores por lado).
 * Igual que ElevatorConfig: se valida al crearla y hay una para el robot y otra para simular.
 */
public record TankConfig(
    int leftLeaderId,
    int leftFollowerId,
    int rightLeaderId,
    int rightFollowerId,
    boolean brushed, // true = CIM con escobillas; false = NEO
    boolean leftInverted,
    boolean rightInverted,
    boolean followersOppositeOfLeader, // true = el de atrás gira al revés que el de adelante
    int currentLimitAmps,
    double maxDriveVolts, // tope de voltaje al manejar (de 12 V)
    double turnScale, // 0..1, qué tan rápido gira con el stick
    double deadband) {

  public TankConfig {
    int[] ids = {leftLeaderId, leftFollowerId, rightLeaderId, rightFollowerId};
    for (int i = 0; i < ids.length; i++) {
      if (ids[i] < 1 || ids[i] > 62) {
        throw new IllegalArgumentException("CAN ID fuera de rango (1-62): " + ids[i]);
      }
      for (int j = i + 1; j < ids.length; j++) {
        if (ids[i] == ids[j]) {
          throw new IllegalArgumentException("CAN ID repetido en el tanque: " + ids[i]);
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

  /** Comprueba que el tanque no use un CAN ID que ya usa otro mecanismo. */
  public boolean usesCanId(int id) {
    return id == leftLeaderId || id == leftFollowerId || id == rightLeaderId || id == rightFollowerId;
  }

  /**
   * Valores del robot real, tomados del código de Iñaki (TankConstants): izquierda 1 y 2,
   * derecha 3 y 4, CIM con escobillas, izquierda invertida, 40 A, zona muerta 0.05.
   * Líderes = motores de adelante (1 y 3); followers = los de atrás (2 y 4), invertidos.
   *
   * <p>OJO: si en un lado los dos CIM "pelean" (zumban, se calientan y la rueda no gira),
   * cambia followersOppositeOfLeader a false.
   */
  public static final TankConfig REAL =
      new TankConfig(1, 2, 3, 4, true, true, false, true, 40, 8.0, 0.7, 0.05);

  public static final TankConfig SIM =
      new TankConfig(1, 2, 3, 4, true, true, false, true, 40, 8.0, 0.7, 0.05);
}
