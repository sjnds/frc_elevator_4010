package frc.robot.subsystems.elevator;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;

/**
 * IO real del elevador: 2 NEO, cada uno en su SPARK MAX (5 izquierdo, 6 derecho).
 *
 * <p>Igual que el tanque: NO se usa modo follower. El roboRIO calcula el PID con el encoder del
 * NEO 5 y le manda el MISMO voltaje a los dos motores, cada uno con su propia inversión (de
 * {@link frc.robot.Constants.ElevatorConstants}). Así se puede probar cada NEO por separado.
 *
 * <p>Los límites de altura se revisan aquí en software: arriba del máximo no deja subir, abajo
 * del mínimo no deja bajar. En el modo Test se pueden apagar.
 */
public class ElevatorIOSparkMax implements ElevatorIO {

  private final SparkMax[] sparks = new SparkMax[2]; // 0 = líder (ID 5), 1 = derecho (ID 6)
  private final RelativeEncoder encoder;
  private final PIDController pid;
  private final ElevatorConfig cfg;
  private final boolean[] configOk = new boolean[2];
  private boolean limitsEnabled = true;

  private boolean closedLoop = false;
  private double setpointMeters = 0.0;
  private double feedforwardVolts = 0.0;
  private final double[] commandedVolts = new double[2];

  public ElevatorIOSparkMax(ElevatorConfig cfg) {
    this.cfg = cfg;
    sparks[0] = new SparkMax(cfg.leaderCanId(), MotorType.kBrushless);
    sparks[1] = new SparkMax(cfg.followerCanId(), MotorType.kBrushless);
    configOk[0] = configure(sparks[0], cfg.leaderInverted());
    configOk[1] = configure(sparks[1], cfg.followerInverted());
    encoder = sparks[0].getEncoder();
    encoder.setPosition(cfg.minHeightMeters()); // al prender, el carro debe estar abajo
    pid = new PIDController(cfg.kP(), cfg.kI(), cfg.kD());
  }

  /** Configura un NEO. Regresa false si el SPARK no contestó por CAN (ID mal o sin cable). */
  private boolean configure(SparkMax spark, boolean inverted) {
    double metersPerRot = cfg.metersPerMotorRotation();
    SparkMaxConfig c = new SparkMaxConfig();
    c.disableFollowerMode(); // por si en REV Hardware Client quedó como follower
    c.idleMode(IdleMode.kBrake)
        .inverted(inverted)
        .smartCurrentLimit(cfg.currentLimitAmps())
        .voltageCompensation(12.0);
    c.encoder
        .positionConversionFactor(metersPerRot) // rotaciones -> metros
        .velocityConversionFactor(metersPerRot / 60.0); // RPM -> m/s
    c.softLimit.forwardSoftLimitEnabled(false).reverseSoftLimitEnabled(false);
    REVLibError r =
        spark.configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    return r == REVLibError.kOk;
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = encoder.getPosition();
    inputs.velocityMps = encoder.getVelocity();

    if (closedLoop) {
      double volts = pid.calculate(inputs.positionMeters, setpointMeters) + feedforwardVolts;
      commandedVolts[0] = volts;
      commandedVolts[1] = volts;
    }
    for (int i = 0; i < 2; i++) {
      double v = applyLimits(commandedVolts[i], inputs.positionMeters);
      sparks[i].setVoltage(MathUtil.clamp(v, -12.0, 12.0));
    }

    inputs.appliedVolts = sparks[0].getAppliedOutput() * sparks[0].getBusVoltage();
    inputs.followerAppliedVolts = sparks[1].getAppliedOutput() * sparks[1].getBusVoltage();
    inputs.leaderCurrentAmps = sparks[0].getOutputCurrent();
    inputs.followerCurrentAmps = sparks[1].getOutputCurrent();
    inputs.leaderTempCelsius = sparks[0].getMotorTemperature();
    inputs.leaderFalla = sparks[0].hasActiveFault();
    inputs.followerFalla = sparks[1].hasActiveFault();
    inputs.leaderConfigOk = configOk[0];
    inputs.followerConfigOk = configOk[1];
    inputs.followerVelocityMps = sparks[1].getEncoder().getVelocity();
  }

  /** No deja pasar del máximo subiendo ni del mínimo bajando (salvo en modo Test). */
  private double applyLimits(double volts, double position) {
    if (!limitsEnabled) {
      return volts;
    }
    if (position >= cfg.maxHeightMeters() && volts > 0) {
      return 0.0;
    }
    if (position <= cfg.minHeightMeters() && volts < 0) {
      return 0.0;
    }
    return volts;
  }

  @Override
  public void setPositionSetpoint(double positionMeters, double feedforwardVolts) {
    if (!closedLoop) {
      pid.reset();
    }
    closedLoop = true;
    setpointMeters = cfg.clampHeight(positionMeters);
    this.feedforwardVolts = feedforwardVolts;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    commandedVolts[0] = volts;
    commandedVolts[1] = volts;
  }

  @Override
  public void setMotorVoltage(int indice, double volts) {
    closedLoop = false;
    commandedVolts[0] = indice == 0 ? volts : 0.0;
    commandedVolts[1] = indice == 1 ? volts : 0.0;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }

  @Override
  public void resetPosition(double positionMeters) {
    encoder.setPosition(positionMeters);
  }

  @Override
  public void setSoftLimitsEnabled(boolean enabled) {
    limitsEnabled = enabled;
  }
}
