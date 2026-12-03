package frc.robot;

/**
 * TODOS los CAN IDs y direcciones de motores del robot, en un solo lugar y escritos a mano.
 *
 * <p>Cada motor tiene su ID y su inversión propios; ningún valor se calcula a partir de otro.
 * Si cambias un cable o un SPARK MAX, solo cambias esta clase.
 *
 * <pre>
 *            ADELANTE (líderes)
 *   [1] izq adelante      [3] der adelante
 *   [2] izq atrás         [4] der atrás
 *            ATRÁS (followers)
 *   Elevador: [5] NEO izquierdo (su encoder mide la altura), [6] NEO derecho
 * </pre>
 */
public final class Constants {
  private Constants() {}

  /** Tanque: 4 CIM con escobillas, cada uno en su SPARK MAX. */
  public static final class TankConstants {
    private TankConstants() {}

    public static final int LEFT_FRONT_ID = 1; // líder izquierdo
    public static final boolean LEFT_FRONT_INVERTED = true;

    public static final int LEFT_BACK_ID = 2; // follower izquierdo
    // Igual que su líder: con los followers al revés este lado "peleaba" y no giraba.
    public static final boolean LEFT_BACK_INVERTED = true;

    public static final int RIGHT_FRONT_ID = 3; // líder derecho
    public static final boolean RIGHT_FRONT_INVERTED = false;

    public static final int RIGHT_BACK_ID = 4; // follower derecho
    // Al revés que su líder: con los followers iguales este lado era el que no giraba.
    public static final boolean RIGHT_BACK_INVERTED = true;
  }

  /** Elevador: 2 NEO en la misma caja (giran hacia el mismo lado). */
  public static final class ElevatorConstants {
    private ElevatorConstants() {}

    public static final int LEFT_ID = 5; // NEO izquierdo
    public static final boolean LEFT_INVERTED = true;
    public static final int RIGHT_ID = 6; // NEO derecho
    /**
     * Inversión PROPIA del NEO derecho. Igual que LEFT_INVERTED = los dos giran hacia el mismo
     * lado (así deben ir si los dos NEO están montados igual en la misma caja).
     */
    public static final boolean RIGHT_INVERTED = true;
  }
}
