package frc.robot.subsystems.elevator;

/**
 * Constantes del elevador (estilo del mentor: una clase de constantes por subsistema).
 *
 * UNIDADES: todo está en ROTACIONES DEL MOTOR (factor de conversión = 1.0). Así los valores
 * coinciden 1 a 1 con lo que ves en REV Hardware Client, y las ganancias PID que ya
 * probaron ahí se pueden copiar directo aquí.
 *
 * Los valores marcados con TODO son de ejemplo: cámbialos por los reales de tu robot.
 */
public final class Elevator_constants {

  private Elevator_constants() {} // no se instancia

  // ---------------- CAN ----------------
  /** TODO: confirma los IDs en REV Hardware Client (pestaña de cada SPARK MAX). */
  public static final int LEADER_CAN_ID = 1;
  public static final int FOLLOWER_CAN_ID = 2;

  // ---------------- Dirección ----------------
  /** true si al mandar voltaje positivo el elevador BAJA (debe subir con positivo). */
  public static final boolean LEADER_INVERTED = false;
  /**
   * true si el follower gira en sentido contrario al líder. Casi siempre es true cuando los dos
   * NEO están montados "en espejo" sobre el mismo eje. Si al probar los motores pelean entre sí
   * (zumban, se calientan, no se mueven) este valor está mal.
   */
  public static final boolean FOLLOWER_OPPOSITE_OF_LEADER = true;

  // ---------------- PID (en el SPARK MAX, slot 0) ----------------
  /** TODO: copia aquí las constantes que encontraron en REV Hardware Client. */
  public static final double kP = 0.1;
  public static final double kI = 0.0;
  public static final double kD = 0.0;

  /** Voltaje extra para vencer la gravedad (feedforward). Empieza en 0 y súbelo poco a poco. */
  public static final double kG_VOLTS = 0.0;

  /** Salida máxima del PID (-1 a 1). Limitarla al inicio evita sustos. */
  public static final double PID_MIN_OUTPUT = -0.4;
  public static final double PID_MAX_OUTPUT = 0.6;

  // ---------------- Límites suaves (soft limits) ----------------
  /** Posición más baja permitida (rotaciones). El encoder vale 0 al prender el robot. */
  public static final double MIN_POSITION_ROT = 0.0;
  /** TODO: mide cuántas rotaciones da el motor de abajo hasta arriba y deja margen. */
  public static final double MAX_POSITION_ROT = 50.0;

  // ---------------- Corriente ----------------
  /** Límite de corriente de cada NEO (A). 40 A es típico para elevador. */
  public static final int CURRENT_LIMIT_AMPS = 40;
  /** Si la corriente pasa de esto y el motor casi no se mueve por STALL_TIME_S, se apaga. */
  public static final double STALL_CURRENT_AMPS = 35.0;
  public static final double STALL_VELOCITY_RPM = 50.0;
  public static final double STALL_TIME_S = 0.5;

  // ---------------- Uso ----------------
  /** Error permitido para decir "ya llegó" (rotaciones). */
  public static final double TOLERANCE_ROT = 0.5;
  /** Voltaje máximo en modo manual (de 12 V). */
  public static final double MANUAL_MAX_VOLTS = 4.0;

  // Alturas predefinidas (rotaciones). TODO: ajústalas.
  public static final double POSITION_BOTTOM = 0.0;
  public static final double POSITION_MIDDLE = 20.0;
  public static final double POSITION_TOP = 45.0;
}
