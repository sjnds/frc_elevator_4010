package frc.robot.subsystems.elevator;

import frc.robot.Constants.ElevatorConstants;

public record ElevatorConfig(

    int leaderCanId,
    int followerCanId,
    boolean leaderInverted,
    boolean followerInverted,
    double gearRatio,
    double drumDiameterMeters,
    int stageMultiplier,
    int currentLimitAmps,

    double minHeightMeters,
    double maxHeightMeters,

    double kP,
    double kI,
    double kD,

    double kS,
    double kG,
    double kV,
    double kA,

    double maxVelocityMps,
    double maxAccelerationMps2,

    double toleranceMeters,
    double manualMaxVolts,
    double stallCurrentAmps,
    double stallTimeSeconds) {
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

  public double metersPerMotorRotation() {
    return Math.PI * drumDiameterMeters * stageMultiplier / gearRatio;
  }

  public double clampHeight(double heightMeters) {
    return Math.max(minHeightMeters, Math.min(maxHeightMeters, heightMeters));
  }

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

  public static final ElevatorConfig SIM =
      new ElevatorConfig(
          REAL.leaderCanId(), REAL.followerCanId(), REAL.leaderInverted(), REAL.followerInverted(),
          REAL.gearRatio(), REAL.drumDiameterMeters(), REAL.stageMultiplier(),
          REAL.currentLimitAmps(), REAL.minHeightMeters(), REAL.maxHeightMeters(),
          60.0, 0.0, 0.0, 0.0, REAL.kG(), REAL.kV(), REAL.kA(),
          REAL.maxVelocityMps(), REAL.maxAccelerationMps2(), REAL.toleranceMeters(),
          REAL.manualMaxVolts(), 1000.0, REAL.stallTimeSeconds());
}
