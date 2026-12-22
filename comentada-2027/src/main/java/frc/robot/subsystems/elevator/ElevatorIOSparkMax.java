package frc.robot.subsystems.elevator;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants;
import org.wpilib.math.controller.PIDController;

/**
 * IO real del elevador: 2 NEO, cada uno en su SPARK MAX (5 izquierdo, 6 derecho).
 *
 * <p>Igual que el tanque: NO se usa modo follower. El Systemcore calcula el PID con el encoder del
 * NEO 5 y le manda el MISMO voltaje a los dos motores, cada uno con su propia inversión (de
 * {@link frc.robot.Constants.ElevatorConstants}). Así se puede probar cada NEO por separado.
 *
 * <p>Los límites de altura se revisan aquí en software: arriba del máximo no deja subir, abajo
 * del mínimo no deja bajar. En el modo Utility (antes Test) se pueden apagar.
 *
 * <p>[2027] El firmware 27 de los SPARK quitó los factores de conversión: el encoder SIEMPRE da
 * rotaciones del motor y RPM. Por eso aquí multiplicamos por {@code metersPerRot} para tener
 * metros y m/s (antes lo hacía el SPARK con positionConversionFactor).
 */
public class ElevatorIOSparkMax implements ElevatorIO {

  private final SparkMax[] sparks = new SparkMax[2]; // 0 = líder (ID 5), 1 = derecho (ID 6)
  private final RelativeEncoder encoder;
  private final PIDController pid;
  private final ElevatorConfig cfg;
  private final double metersPerRot; // [2027] metros que sube el carro por cada vuelta del motor
  private final boolean[] configOk = new boolean[2];
  private boolean limitsEnabled = true;

  private boolean closedLoop = false;
  private double setpointMeters = 0.0;
  private double feedforwardVolts = 0.0;
  private final double[] commandedVolts = new double[2];

  // Crea los 2 SPARK MAX (kBrushless = NEO), los configura y pone el encoder en 0.
  // OJO: el robot debe prenderse con el carro hasta abajo, porque aquí se dice "esto es 0".
  public ElevatorIOSparkMax(ElevatorConfig cfg) {
    this.cfg = cfg;
    this.metersPerRot = cfg.metersPerMotorRotation();
    // [2027] REVLib 2027 pide primero el bus CAN del Systemcore.
    sparks[0] = new SparkMax(Constants.CAN_BUS, cfg.leaderCanId(), MotorType.kBrushless);
    sparks[1] = new SparkMax(Constants.CAN_BUS, cfg.followerCanId(), MotorType.kBrushless);
    configOk[0] = configure(sparks[0], cfg.leaderInverted());
    configOk[1] = configure(sparks[1], cfg.followerInverted());
    encoder = sparks[0].getEncoder();
    resetPosition(cfg.minHeightMeters()); // al prender, el carro debe estar abajo
    pid = new PIDController(cfg.kP(), cfg.kI(), cfg.kD());
  }

  /** Configura un NEO. Regresa false si el SPARK no contestó por CAN (ID mal o sin cable). */
  // Configura un SPARK MAX. Pasos:
  // 1) disableFollowerMode: borra el modo follower que pudo quedar de REV Hardware Client.
  // 2) kBrake: al soltar, el motor frena (no se cae el carro).
  // 3) smartCurrentLimit: protege motor y breaker.
  // 4) configure(..., kResetSafeParameters, kPersistParameters): vuelve a fábrica, aplica y guarda.
  // Regresa false si el SPARK no contestó (ID equivocado, sin cable CAN o firmware viejo).
  private boolean configure(SparkMax spark, boolean inverted) {
    SparkMaxConfig c = new SparkMaxConfig();
    c.disableFollowerMode(); // por si en REV Hardware Client quedó como follower
    c.idleMode(IdleMode.kBrake)
        .inverted(inverted)
        .smartCurrentLimit(cfg.currentLimitAmps())
        .voltageCompensation(12.0);
    // [2027] Aquí antes iban positionConversionFactor y velocityConversionFactor. REVLib 2027 ya
    // no los tiene; la conversión a metros se hace en updateInputs().
    c.softLimit.forwardSoftLimitEnabled(false).reverseSoftLimitEnabled(false);
    REVLibError r =
        spark.configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    return r == REVLibError.kOk;
  }

  // Cada 20 ms: lee el encoder, calcula el PID (si está en modo posición) y manda el voltaje a
  // los DOS NEO. PID: volts = kP × error + kD × (cambio del error); luego se suma el feedforward.
  // Ejemplo: objetivo 0.50 m, está en 0.45 m → error 0.05 → 20 × 0.05 = 1 V + kG 0.22 V = 1.22 V.
  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    // [2027] El encoder da rotaciones del motor. Rotaciones × metros por rotación = altura.
    // Ejemplo: π × 0.0446 m / 11.4545 = 0.0122 m por vuelta; 41 vueltas ≈ 0.50 m.
    // Cada lectura de REVLib 2027 es un Signal: .get() saca el número.
    inputs.positionMeters = encoder.getPosition().get() * metersPerRot;
    inputs.velocityMps = rpmToMps(encoder.getVelocity().get());

    if (closedLoop) {
      double volts = pid.calculate(inputs.positionMeters, setpointMeters) + feedforwardVolts;
      commandedVolts[0] = volts;
      commandedVolts[1] = volts;
    }
    for (int i = 0; i < 2; i++) {
      double v = applyLimits(commandedVolts[i], inputs.positionMeters);
      sparks[i].setVoltage(Math.clamp(v, -12.0, 12.0));
    }

    inputs.appliedVolts = sparks[0].getAppliedOutput().get() * sparks[0].getBusVoltage().get();
    inputs.followerAppliedVolts =
        sparks[1].getAppliedOutput().get() * sparks[1].getBusVoltage().get();
    inputs.leaderCurrentAmps = sparks[0].getOutputCurrent().get();
    inputs.followerCurrentAmps = sparks[1].getOutputCurrent().get();
    inputs.leaderTempCelsius = sparks[0].getMotorTemperature().get();
    inputs.leaderFalla = sparks[0].hasActiveFault().get();
    inputs.followerFalla = sparks[1].hasActiveFault().get();
    // [2027] isValid() se vuelve false si el SPARK deja de mandar datos por CAN.
    inputs.leaderConfigOk = configOk[0] && sparks[0].getOutputCurrent().isValid();
    inputs.followerConfigOk = configOk[1] && sparks[1].getOutputCurrent().isValid();
    inputs.followerVelocityMps = rpmToMps(sparks[1].getEncoder().getVelocity().get());
  }

  // [2027] RPM del motor -> m/s del carro: (vueltas por minuto × metros por vuelta) / 60 s.
  private double rpmToMps(double motorRpm) {
    return motorRpm * metersPerRot / 60.0;
  }

  /** No deja pasar del máximo subiendo ni del mínimo bajando (salvo en modo Utility). */
  // Límites de software: arriba del máximo no deja subir; abajo del mínimo no deja bajar.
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

  // Pide ir a una posición. El PID se calcula en updateInputs().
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

  // [2027] El encoder guarda rotaciones, así que convertimos metros -> rotaciones.
  @Override
  public void resetPosition(double positionMeters) {
    encoder.setPosition(positionMeters / metersPerRot);
  }

  @Override
  public void setSoftLimitsEnabled(boolean enabled) {
    limitsEnabled = enabled;
  }
}
