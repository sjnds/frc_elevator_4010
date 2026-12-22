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
    // ---- PID (volts por metro de error). [2027] Corre en el Systemcore cada 20 ms, no en el SPARK ----
    double kP,
    double kI,
    double kD,
    // ---- Feedforward (volts), calculado en el Systemcore cada 20 ms ----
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

  /** Valores del robot real: TODOS salen de {@link ElevatorConstants}. */
  public static final ElevatorConfig REAL =
      new ElevatorConfig(
          ElevatorConstants.LEFT_ID,
          ElevatorConstants.RIGHT_ID,
          ElevatorConstants.LEFT_INVERTED,
          ElevatorConstants.RIGHT_INVERTED,
          ElevatorConstants.GEAR_RATIO,
          ElevatorConstants.SPROCKET_DIAMETER_METERS,
          ElevatorConstants.STAGES,
          ElevatorConstants.CURRENT_LIMIT_AMPS,
          ElevatorConstants.MIN_HEIGHT_METERS,
          ElevatorConstants.MAX_HEIGHT_METERS,
          ElevatorConstants.kP,
          ElevatorConstants.kI,
          ElevatorConstants.kD,
          ElevatorConstants.kS,
          ElevatorConstants.kG,
          ElevatorConstants.kV,
          ElevatorConstants.kA,
          ElevatorConstants.MAX_VELOCITY_MPS,
          ElevatorConstants.MAX_ACCELERATION_MPS2,
          ElevatorConstants.TOLERANCE_METERS,
          ElevatorConstants.MANUAL_MAX_VOLTS,
          ElevatorConstants.STALL_CURRENT_AMPS,
          ElevatorConstants.STALL_TIME_SECONDS);

  /**
   * Valores para simular en la computadora: los mismos, pero con el kP que encontró la
   * simulación (60) y sin protección de atasco (en la simulación no hay atascos reales).
   */
  public static final ElevatorConfig SIM =
      new ElevatorConfig(
          REAL.leaderCanId(), REAL.followerCanId(), REAL.leaderInverted(), REAL.followerInverted(),
          REAL.gearRatio(), REAL.drumDiameterMeters(), REAL.stageMultiplier(),
          REAL.currentLimitAmps(), REAL.minHeightMeters(), REAL.maxHeightMeters(),
          60.0, 0.0, 0.0, 0.0, REAL.kG(), REAL.kV(), REAL.kA(),
          REAL.maxVelocityMps(), REAL.maxAccelerationMps2(), REAL.toleranceMeters(),
          REAL.manualMaxVolts(), 1000.0, REAL.stallTimeSeconds());
}
