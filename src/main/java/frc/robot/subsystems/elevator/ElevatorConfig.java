package frc.robot.subsystems.elevator;

import frc.robot.Constants.ElevatorConstants;

/**
 * Configuración INMUTABLE del elevador (un record de Java 17).
 *
 * Unidades: METROS de altura del carro. Para el robot real y la simulación se crean dos
 * instancias distintas ({@link #REAL} y {@link #SIM}), sin cambiar ninguna otra clase.
 * El constructor valida los datos: si algo no tiene sentido, el código truena al arrancar
 * en vez de mover el elevador con valores peligrosos.
 */
public record ElevatorConfig(
    // ---- Hardware ----
    int leaderCanId,
    int followerCanId,
    boolean leaderInverted,
    boolean followerInverted, // inversión PROPIA del NEO derecho (ya no es "respecto al líder")
    double gearRatio, // vueltas del motor por 1 vuelta del tambor/sprocket
    double drumDiameterMeters, // diámetro del tambor o del sprocket
    int stageMultiplier, // 1 = una etapa; 2 = cascada de 2 etapas, etc.
    int currentLimitAmps,
    // ---- Límites ----
    double minHeightMeters,
    double maxHeightMeters,
    // ---- PID dentro del SPARK MAX (salida -1..1 por metro de error) ----
    double kP,
    double kI,
    double kD,
    // ---- Feedforward (volts), calculado en el roboRIO cada 20 ms ----
    double kS,
    double kG,
    double kV, // volts por (m/s)
    double kA, // volts por (m/s^2)
    // ---- Perfil de movimiento ----
    double maxVelocityMps,
    double maxAccelerationMps2,
    // ---- Uso ----
    double toleranceMeters,
    double manualMaxVolts,
    double stallCurrentAmps,
    double stallTimeSeconds) {

  /** Validación (constructor compacto del record). */
  public ElevatorConfig {
    if (leaderCanId == followerCanId) {
      throw new IllegalArgumentException("Líder y follower no pueden compartir CAN ID");
    }
    if (leaderCanId < 1 || leaderCanId > 62 || followerCanId < 1 || followerCanId > 62) {
      throw new IllegalArgumentException("Los CAN ID de SPARK MAX van de 1 a 62");
    }
    if (maxHeightMeters <= minHeightMeters) {
      throw new IllegalArgumentException("maxHeight debe ser mayor que minHeight");
    }
    if (gearRatio <= 0 || drumDiameterMeters <= 0 || stageMultiplier < 1) {
      throw new IllegalArgumentException("Relación/tambor/etapas inválidos");
    }
    if (currentLimitAmps <= 0 || currentLimitAmps > 80) {
      throw new IllegalArgumentException("Límite de corriente fuera de rango (1-80 A)");
    }
    if (maxVelocityMps <= 0 || maxAccelerationMps2 <= 0) {
      throw new IllegalArgumentException("Velocidad/aceleración máximas deben ser > 0");
    }
  }

  /** Metros de altura que sube el carro por cada rotación del motor. */
  public double metersPerMotorRotation() {
    return Math.PI * drumDiameterMeters * stageMultiplier / gearRatio;
  }

  /** Recorta una altura pedida a los límites. */
  public double clampHeight(double heightMeters) {
    return Math.max(minHeightMeters, Math.min(maxHeightMeters, heightMeters));
  }

  /**
   * Valores del robot real. CAN IDs, inversión, relación y corriente vienen del código de Iñaki
   * (ElevatorConstants: LEFT_ID 5, RIGHT_ID 6, MOTORS_INVERTED true, 1/11.4545, 30 A).
   */
  public static final ElevatorConfig REAL =
      new ElevatorConfig(
          ElevatorConstants.LEFT_ID,
          ElevatorConstants.RIGHT_ID,
          ElevatorConstants.LEFT_INVERTED,
          ElevatorConstants.RIGHT_INVERTED,
          11.4545, // relación de Iñaki (CONVERSION_FACTOR = 1/11.4545)
          0.0445, // TODO diámetro del sprocket/tambor (m)
          1,
          30, // Iñaki CURRENT_LIMIT
          0.0,
          1.20, // TODO altura máxima de recorrido (m)
          24.0, // kP en VOLTS por metro de error (el PID ahora corre en el roboRIO)
          0.0,
          0.0,
          0.0, // kS
          0.35, // kG: TODO medir (volts para sostener el carro quieto)
          0.0, // kV
          0.0, // kA
          1.0, // m/s (empieza lento)
          2.0, // m/s^2
          0.02, // 2 cm
          4.0, // volts máximos en manual (Iñaki usaba 10% = ~1.2 V, muy poco para subir)
          25.0, // A de atasco: menor que el límite de 30 A para que sí se detecte
          0.5);

  /** Valores para simular en la Mac (la física la hace WPILib ElevatorSim). */
  public static final ElevatorConfig SIM =
      new ElevatorConfig(
          ElevatorConstants.LEFT_ID, ElevatorConstants.RIGHT_ID, ElevatorConstants.LEFT_INVERTED,
          ElevatorConstants.RIGHT_INVERTED, 11.4545, 0.0445, 1, 30, 0.0, 1.20, 40.0, 0.0, 0.0, 0.0, 0.35, 0.0, 0.0,
          1.0, 2.0, 0.02, 4.0, 1000.0, 0.5);
}
