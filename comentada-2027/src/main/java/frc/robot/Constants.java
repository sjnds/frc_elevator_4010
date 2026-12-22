package frc.robot;

import org.wpilib.hardware.bus.CANPort;

/**
 * ============================================================================================
 *  CONSTANTS: TODOS los números del robot en un solo lugar.
 * ============================================================================================
 *
 * <p>¿Para qué sirve? Si cambias un cable, un SPARK MAX o quieres afinar el PID, SOLO tocas esta
 * clase. El resto del código lee de aquí. Así nadie busca "números mágicos" por 10 archivos.
 *
 * <p>Reglas:
 * <ul>
 *   <li>{@code public static final} = constante: se lee desde cualquier clase como
 *       {@code Constants.TankConstants.LEFT_FRONT_ID} y NO cambia mientras el robot corre.
 *   <li>Cada motor tiene su ID y su inversión escritos a mano. Nada se calcula "según el orden".
 *   <li>Las unidades van en el nombre o en el comentario (metros, volts, amperes).
 * </ul>
 *
 * <pre>
 *                 FRENTE DEL ROBOT (lado del elevador)
 *        [1] izq adelante (líder)     [3] der adelante (líder)
 *        [2] izq atrás   (follower)   [4] der atrás   (follower)
 *
 *   Elevador: [5] NEO izquierdo (su encoder mide la altura)   [6] NEO derecho
 *   Intake (en el carro del elevador): [7] NEO de las ruedas verdes
 * </pre>
 */
public final class Constants {
  private Constants() {} // nadie debe crear un "new Constants()": solo se usan sus valores

  /**
   * [2027] Bus CAN donde están los 7 SPARK MAX y la PDP. La roboRIO tenía UN solo bus CAN; el
   * Systemcore tiene cinco (CAN_S0 a CAN_S4), así que cada aparato CAN debe decir en cuál está.
   * Si un día cablean motores en otro conector del Systemcore, cambien esto (o creen otra
   * constante para ese grupo de motores).
   */
  public static final CANPort CAN_BUS = CANPort.CAN_S0;

  /** Puerto del control en el Driver Station (pestaña USB Devices, lugar 0). */
  public static final int DRIVER_CONTROLLER_PORT = 0;

  // ==========================================================================================
  //  TANQUE: 4 CIM con escobillas (brushed), cada uno en su SPARK MAX
  // ==========================================================================================
  public static final class TankConstants {
    private TankConstants() {}

    // ---- CAN IDs + inversión de CADA motor ----
    // "Invertido" = el motor gira al revés cuando le mandas voltaje positivo.
    // En un tanque los motores de un lado miran hacia el lado contrario que los del otro,
    // por eso un lado va invertido y el otro no (si no, al "avanzar" el robot giraría).
    public static final int LEFT_FRONT_ID = 1; // líder izquierdo
    public static final boolean LEFT_FRONT_INVERTED = true;

    public static final int LEFT_BACK_ID = 2; // follower izquierdo
    public static final boolean LEFT_BACK_INVERTED = true; // igual que su compañero de caja

    public static final int RIGHT_FRONT_ID = 3; // líder derecho
    public static final boolean RIGHT_FRONT_INVERTED = false;

    public static final int RIGHT_BACK_ID = 4; // follower derecho
    // El lado izquierdo SÍ se mueve con sus dos motores iguales (true/true), así que el derecho
    // debe ir igual entre sí (false/false). Para comprobarlo: en modo Utility mueve el 3 solo y
    // luego el 4 solo; si los dos empujan la rueda hacia ADELANTE, este valor está bien.
    public static final boolean RIGHT_BACK_INVERTED = false;

    /** true = CIM (escobillas). Si algún día cambian a NEO, pon false. */
    public static final boolean BRUSHED = true;

    // ---- Manejo ----
    /** Amperes máximos por motor. 40 A coincide con los breakers de 40 A del PDP. */
    public static final int CURRENT_LIMIT_AMPS = 40;
    /** Volts máximos al manejar (de 12). 8 V = ~66 %: más fácil de controlar al aprender. */
    public static final double MAX_DRIVE_VOLTS = 8.0;
    /** Qué tan rápido gira (0 a 1). 0.7 = el giro es 70 % del avance máximo. */
    public static final double TURN_SCALE = 0.7;
    /** Zona muerta del stick: abajo de 5 % se toma como 0 (los sticks nunca regresan a 0 exacto). */
    public static final double DEADBAND = 0.05;
    /** Voltaje de la prueba de un solo motor en modo Utility. */
    public static final double TEST_VOLTS = 3.0;
  }

  // ==========================================================================================
  //  ELEVADOR: 2 NEO en la misma caja de engranes, cadena con sprocket
  // ==========================================================================================
  public static final class ElevatorConstants {
    private ElevatorConstants() {}

    // ---- CAN IDs + inversión ----
    public static final int LEFT_ID = 5; // NEO izquierdo (su encoder mide la altura)
    public static final boolean LEFT_INVERTED = true;
    public static final int RIGHT_ID = 6; // NEO derecho
    /** Los dos NEO están montados igual en la misma caja: deben llevar la MISMA inversión. */
    public static final boolean RIGHT_INVERTED = true;

    // ---- Mecánica (cambia esto si cambian engranes o sprocket) ----
    /** Vueltas del motor por 1 vuelta del sprocket. Del código de Iñaki: 1/11.4545. */
    public static final double GEAR_RATIO = 11.4545;
    /**
     * Diámetro de paso del sprocket que jala la cadena, en metros.
     * Ejemplo: 22 dientes, cadena #25 (paso 0.25") → 0.25 / sin(180°/22) = 1.757" = 0.0446 m.
     * CÓMO CONFIRMARLO SIN CONTAR DIENTES: con el carro hasta abajo prende el robot, súbelo
     * hasta el tope en modo Utility y lee "Elevador/Rotaciones motor" en AdvantageScope o Elastic.
     * Diámetro correcto = 1.36 × GEAR_RATIO / (π × rotaciones). Ejemplo: 111 rotaciones →
     * 1.36 × 11.4545 / (3.1416 × 111) = 0.0447 m (este valor ya estaría bien).
     * Si sale ~0.022 m, el elevador es de 2 etapas: pon STAGES = 2 y deja 0.0446.
     */
    public static final double SPROCKET_DIAMETER_METERS = 0.0446;
    /** 1 = una sola etapa (el carro sube lo mismo que la cadena). 2 = cascada de 2 etapas. */
    public static final int STAGES = 1;
    /** Altura más baja que puede pedir el código (0 = hasta abajo). */
    public static final double MIN_HEIGHT_METERS = 0.0;
    /**
     * Recorrido medido por Jacob: 136 cm. Dejamos 3 cm de margen para no pegar en el tope.
     */
    public static final double MAX_HEIGHT_METERS = 1.33;
    /** Amperes máximos por NEO (Iñaki usaba 30 A). */
    public static final int CURRENT_LIMIT_AMPS = 30;

    // ---- PID (corre en el Systemcore, cada 20 ms) ----
    // Salida en VOLTS por metro de error. Ejemplo: kP = 20 y el carro está 5 cm abajo del
    // punto → 20 × 0.05 = 1 V extra hacia arriba.
    // Elegidos con simulación: el modelo aguanta hasta kP = 80 sin pasarse, pero en el robot
    // real empezamos con 1/4 de eso para ir seguros.
    public static final double kP = 20.0;
    public static final double kI = 0.0; // casi nunca se usa en elevadores
    public static final double kD = 0.5; // frena un poco al llegar

    // ---- Feedforward (volts que el código "ya sabe" que necesita, sin esperar error) ----
    // Calculados con la física del NEO, relación 11.45:1, sprocket de 44.6 mm y una carga de
    // ~10 kg: carro + viga de madera (~7 kg, por fotos) + intake de 7 lb (3.2 kg).
    /** Volts para vencer la fricción (estimado). */
    public static final double kS = 0.30;
    /** Volts para SOSTENER el carro quieto contra la gravedad. Mídelo en el robot (ver doc). */
    public static final double kG = 0.45;
    /** Volts por cada 1 m/s de velocidad. 10.2 → a 0.8 m/s necesita ~8.2 V. */
    public static final double kV = 10.2;
    /** Volts por cada 1 m/s² de aceleración. */
    public static final double kA = 0.045;

    // ---- Perfil de movimiento (qué tan rápido sube) ----
    /** Velocidad máxima: 0.8 m/s (la máxima teórica con 12 V es ~1.18 m/s). */
    public static final double MAX_VELOCITY_MPS = 0.8;
    /** Aceleración máxima: 2 m/s² (llega a 0.8 m/s en 0.4 s). */
    public static final double MAX_ACCELERATION_MPS2 = 2.0;
    /** "Ya llegué" si está a menos de 2 cm del objetivo. */
    public static final double TOLERANCE_METERS = 0.02;

    // ---- Manual y seguridad ----
    /** Volts máximos con los gatillos (más kG). Iñaki usaba 10 % = 1.2 V: muy poco. */
    public static final double MANUAL_MAX_VOLTS = 4.0;
    /** Si el NEO 5 jala más de esto SIN moverse durante STALL_TIME_SECONDS, se apaga. */
    public static final double STALL_CURRENT_AMPS = 25.0;
    public static final double STALL_TIME_SECONDS = 0.5;
    /** Voltaje de las pruebas en modo Utility. */
    public static final double TEST_VOLTS = 3.0;

    // ---- Alturas con nombre (botones A / B / Y) ----
    public static final double HEIGHT_LOW_METERS = 0.0;
    /** Altura para agarrar del piso (botón X): ver IntakeConstants. */
    public static final double HEIGHT_FLOOR_PICKUP_METERS = 0.50;
    public static final double HEIGHT_MID_METERS = 0.65;
    public static final double HEIGHT_HIGH_METERS = 1.30;
  }

  // ==========================================================================================
  //  INTAKE: 1 NEO que mueve 4 ruedas verdes con bandas (2 columnas que giran al revés)
  // ==========================================================================================
  public static final class IntakeConstants {
    private IntakeConstants() {}

    /** TODO: confirma el ID en REV Hardware Client (no puede ser 1 a 6). */
    public static final int CAN_ID = 7;
    /**
     * Jacob: el NEO en sentido HORARIO agarra y ANTIHORARIO suelta.
     * Un SPARK MAX sin invertir gira ANTIHORARIO (visto de frente al eje) con voltaje positivo.
     * Como en el código "positivo = agarrar", lo invertimos para que positivo = horario.
     * Si al probar con X (modo Utility) las ruedas empujan el cubo hacia afuera, cambia a false.
     */
    public static final boolean INVERTED = true;
    /** Vueltas del NEO por vuelta de las ruedas. TODO: cuenta dientes de poleas/engranes. */
    public static final double GEAR_RATIO = 1.0;
    public static final int CURRENT_LIMIT_AMPS = 30;

    // ---- Voltajes (de 12) ----
    /** Agarrar: 8 V. Si el cubo resbala, sube; si lo aplasta o rebota, baja. */
    public static final double INTAKE_VOLTS = 8.0;
    /** Soltar: -6 V (negativo = hacia afuera). */
    public static final double OUTTAKE_VOLTS = -6.0;
    /** Sostener el cubo ya agarrado: 1 V aprieta sin calentar el NEO. */
    public static final double HOLD_VOLTS = 1.0;
    /** Voltaje de la prueba en modo Utility. */
    public static final double TEST_VOLTS = 3.0;

    // ---- Detección de cubo (por corriente) ----
    /** Si al agarrar la corriente pasa 20 A ... */
    public static final double PIECE_CURRENT_AMPS = 20.0;
    /** ... y las ruedas van a menos de 1000 RPM ... */
    public static final double PIECE_MAX_RPM = 1000.0;
    /** ... durante 0.2 s seguidos, entonces "tiene pieza". */
    public static final double PIECE_TIME_SECONDS = 0.2;

    // ---- Medidas (para cálculos y para el doc) ----
    /** La garra mide 41 cm de largo y 32 cm de ancho. */
    public static final double LENGTH_METERS = 0.41;
    public static final double WIDTH_METERS = 0.32;
    /** Ruedas verdes de ~11 cm de diámetro. */
    public static final double WHEEL_DIAMETER_METERS = 0.11;
    /** Placa de montaje en el carro: 15 cm. */
    public static final double MOUNT_PLATE_METERS = 0.15;

    // ---- Alturas medidas con el elevador HASTA ARRIBA (136 cm de recorrido) ----
    /** Parte de abajo de las ruedas al piso: 90 cm. */
    public static final double WHEELS_BOTTOM_AT_TOP_METERS = 0.90;
    /** Parte de arriba del mecanismo ("cabeza") al piso: 117 cm. */
    public static final double HEAD_AT_TOP_METERS = 1.17;
    /**
     * Altura del ELEVADOR para agarrar un cubo del piso: que la parte de abajo de las ruedas
     * quede a 4 cm del piso (las ruedas de 11 cm quedan a media altura del cubo de 15 cm).
     * 1.36 - 0.90 + 0.04 = 0.50 m. TODO: confírmalo en el robot.
     */
    public static final double FLOOR_PICKUP_ELEVATOR_HEIGHT_METERS =
        1.36 - WHEELS_BOTTOM_AT_TOP_METERS + 0.04;
    /** 7 lb = 3.2 kg (ya sumado al kG del elevador). */
    public static final double MASS_KG = 3.2;
    /** Cubos de 15 × 15 × 15 cm. */
    public static final double CUBE_SIZE_METERS = 0.15;
  }
}
