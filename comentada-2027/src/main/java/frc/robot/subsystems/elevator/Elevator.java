package frc.robot.subsystems.elevator;

import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color8Bit;

/**
 * Subsistema del elevador: SOLO lógica. No sabe si hay SPARK MAX, TalonFX o simulación.
 *
 * Cada 20 ms: lee el IO, avanza un perfil trapezoidal (sube suave, sin tirones), calcula el
 * feedforward y le manda al IO el siguiente punto. El PID corre en el controlador principal
 * (Systemcore en 2027, antes roboRIO) dentro de ElevatorIOSparkMax, cada 20 ms.
 */
public class Elevator extends SubsystemBase {

  // Modos del elevador:
  // PROFILED = va a una altura con perfil suave (botones A/B/Y o sostenerse quieto).
  // MANUAL = gatillos. TEST = pruebas del modo Utility (antes Test). STOPPED_BY_FAULT = atasco.
  private enum Mode {
    PROFILED,
    MANUAL,
    TEST,
    STOPPED_BY_FAULT
  }

  private final ElevatorIO io;
  private final ElevatorConfig cfg;
  private final ElevatorIO.ElevatorIOInputs inputs = new ElevatorIO.ElevatorIOInputs();

  // [2027] Antes se guardaba un objeto TrapezoidProfile. Ahora solo se guardan los límites
  // (velocidad y aceleración máximas) y el perfil se genera cada ciclo en periodic().
  private final TrapezoidProfile.Constraints constraints;
  private TrapezoidProfile.State setpoint = new TrapezoidProfile.State();
  private TrapezoidProfile.State goal = new TrapezoidProfile.State();

  private Mode mode = Mode.PROFILED;
  private double manualVolts = 0.0;
  private final Debouncer stallDebouncer;

  /** Dibujo del elevador para la simulación y los dashboards (Elevador/Mecanismo). */
  private final Mechanism2d mechanism = new Mechanism2d(1.0, 2.0);
  private final MechanismLigament2d carriage;
  private final MechanismLigament2d goalMarker;

  /** true cuando el carro está dentro de la tolerancia del objetivo. Úsalo en comandos. */
  public final Trigger atGoal = new Trigger(this::isAtGoal);

  // Constructor. Recibe el IO (real o simulado) y la configuración.
  // TrapezoidProfile = perfil trapezoidal: acelera, va a velocidad constante y frena.
  // Debouncer = "solo cree que hay atasco si dura STALL_TIME_SECONDS seguidos".
  public Elevator(ElevatorIO io, ElevatorConfig cfg) {
    this.io = io;
    this.cfg = cfg;
    this.constraints =
        new TrapezoidProfile.Constraints(cfg.maxVelocityMps(), cfg.maxAccelerationMps2());
    // [2027] kRising ahora se escribe RISING (WPILib 2027 quitó la "k" de los enums).
    this.stallDebouncer = new Debouncer(cfg.stallTimeSeconds(), Debouncer.DebounceType.RISING);

    carriage =
        mechanism
            .getRoot("base", 0.4, 0.1)
            .append(new MechanismLigament2d("carro", 0.05, 90, 10, new Color8Bit(255, 160, 0)));
    goalMarker =
        mechanism
            .getRoot("objetivo", 0.6, 0.1)
            .append(new MechanismLigament2d("objetivo", 0.05, 90, 4, new Color8Bit(0, 200, 255)));
    // [2027] Antes: SmartDashboard.putData("Elevador/Mecanismo", mechanism) aquí, una vez.
    // Ahora el dibujo se manda con Telemetry.log() en cada periodic().
  }

  // =================== Comandos (fábricas) ===================

  /** Ir a una altura con nombre y terminar al llegar. */
  // Comando: ir a una altura con nombre. Ejemplo: elevator.goTo(ElevatorHeight.ARRIBA).
  public Command goTo(ElevatorHeight height) {
    return goTo(height.meters).withName("Elevador a " + height);
  }

  /** Ir a una altura en metros y terminar al llegar. */
  // Comando: ir a una altura en metros y TERMINAR al llegar (sirve para encadenar en autónomo).
  // runOnce(...) fija el objetivo; waitUntil(atGoal) espera hasta estar a menos de 2 cm.
  // Ejemplo: Commands.sequence(elevator.goTo(0.8), tank.driveForSeconds(0.3, 1)).
  public Command goTo(double heightMeters) {
    return runOnce(() -> setGoal(heightMeters)).andThen(Commands.waitUntil(atGoal));
  }

  /** Para el autónomo o para revisar en otros comandos. */
  // Altura actual en metros. Ejemplo: if (elevator.getHeightMeters() > 0.5) { manejar más lento }.
  public double getHeightMeters() {
    return inputs.positionMeters;
  }

  /** Manual mientras dure el comando; al terminar sostiene donde quedó. */
  // Comando manual: percent va de -1 a 1 (gatillos). Se multiplica por MANUAL_MAX_VOLTS y se suma kG
  // para que no se caiga. Al soltar, se queda sosteniendo donde quedó.
  // DoubleSupplier = "una función que regresa un número": se lee cada 20 ms, no solo una vez.
  public Command manual(DoubleSupplier percent) {
    return runEnd(
            () -> {
              mode = Mode.MANUAL;
              manualVolts =
                  MathUtil.applyDeadband(percent.getAsDouble(), 0.1) * cfg.manualMaxVolts();
            },
            this::holdCurrentPosition)
        .withName("Elevador manual");
  }

  /**
   * Modo Utility (antes Test): voltaje directo SIN límites de recorrido ni protección de atasco, para ver si
   * los NEO giran y hacia dónde. Al soltar se apaga y se vuelven a prender los límites.
   */
  // Modo Utility (antes Test): voltaje directo a los DOS NEO sin límites ni protección. Sirve para ver si giran y
  // hacia dónde. Ejemplo: probar(3.0) debería SUBIR el carro despacio. Si baja, cambia las inversiones.
  public Command probar(double volts) {
    return startRun(
            () -> {
              mode = Mode.TEST;
              io.setSoftLimitsEnabled(false);
            },
            () -> io.setVoltage(volts))
        .finallyDo(
            () -> {
              io.stop();
              io.setSoftLimitsEnabled(true);
              resetProfileTo(inputs.positionMeters);
              mode = Mode.PROFILED;
            })
        .withName("Elevador prueba " + volts + " V");
  }

  /** Modo Utility: mueve solo UN NEO (0 = ID 5, 1 = ID 6), sin límites. */
  // Modo Utility: mueve UN solo NEO (0 = ID 5, 1 = ID 6). Sirve para ver si cada uno funciona solo
  // y si giran hacia el mismo lado. Si los dos juntos no se mueven pero solos sí → se están peleando.
  public Command probarMotor(int indice, double volts) {
    return startRun(
            () -> {
              mode = Mode.TEST;
              io.setSoftLimitsEnabled(false);
            },
            () -> io.setMotorVoltage(indice, volts))
        .finallyDo(
            () -> {
              io.stop();
              io.setSoftLimitsEnabled(true);
              resetProfileTo(inputs.positionMeters);
              mode = Mode.PROFILED;
            })
        .withName("Elevador prueba NEO " + (indice == 0 ? 5 : 6));
  }

  /** Marca la posición actual como el fondo. Solo con el carro abajo. */
  // Dice "aquí es 0 m". Úsalo SOLO con el carro hasta abajo. También quita el modo de atasco.
  // ignoringDisable(true) = funciona aunque el robot esté deshabilitado.
  public Command zero() {
    return runOnce(
            () -> {
              io.resetPosition(cfg.minHeightMeters());
              resetProfileTo(cfg.minHeightMeters());
              mode = Mode.PROFILED;
            })
        .ignoringDisable(true)
        .withName("Elevador zero");
  }

  // =================== Lógica interna ===================

  // Cambia el objetivo (recortado a los límites). Si hubo atasco, no hace nada hasta zero().
  private void setGoal(double heightMeters) {
    if (mode == Mode.STOPPED_BY_FAULT) {
      return;
    }
    goal = new TrapezoidProfile.State(cfg.clampHeight(heightMeters), 0.0);
    mode = Mode.PROFILED;
  }

  // Hace que el objetivo sea donde está ahora: el elevador se queda quieto ahí.
  private void holdCurrentPosition() {
    if (mode != Mode.STOPPED_BY_FAULT) {
      resetProfileTo(inputs.positionMeters);
      mode = Mode.PROFILED;
    }
  }

  private void resetProfileTo(double positionMeters) {
    setpoint = new TrapezoidProfile.State(positionMeters, 0.0);
    goal = new TrapezoidProfile.State(positionMeters, 0.0);
  }

  private boolean isAtGoal() {
    return Math.abs(inputs.positionMeters - goal.position) < cfg.toleranceMeters();
  }

  /** Feedforward clásico de elevador: kS*signo(v) + kG + kV*v + kA*a. */
  private double feedforward(double velocity, double acceleration) {
    return cfg.kS() * Math.signum(velocity)
        + cfg.kG()
        + cfg.kV() * velocity
        + cfg.kA() * acceleration;
  }

  // Cada 20 ms: 1) lee sensores, 2) revisa atasco, 3) según el modo manda voltaje o setpoint,
  // 4) publica todo con Telemetry para verlo en AdvantageScope o Elastic.
  // [2027] SmartDashboard.putNumber/putBoolean/putString se cambiaron por Telemetry.log(): un solo
  // método para cualquier tipo de dato. RobotState.isDisabled() antes era
  // DriverStation.isDisabled(), y DriverStationErrors.reportWarning() era
  // DriverStation.reportWarning().
  // REGLA: aquí nunca se usan esperas (sleep) ni ciclos while; todo debe tardar menos de 20 ms.
  @Override
  public void periodic() {
    io.updateInputs(inputs);

    // Deshabilitado: el objetivo sigue al carro para que al habilitar no dé un brinco.
    if (RobotState.isDisabled()) {
      resetProfileTo(inputs.positionMeters);
      if (mode == Mode.MANUAL) {
        mode = Mode.PROFILED;
      }
    }

    // Protección de corriente: atasco = corriente alta y casi sin velocidad.
    boolean stalling =
        inputs.leaderCurrentAmps > cfg.stallCurrentAmps() && Math.abs(inputs.velocityMps) < 0.02;
    if (stallDebouncer.calculate(stalling) && mode != Mode.STOPPED_BY_FAULT && mode != Mode.TEST) {
      mode = Mode.STOPPED_BY_FAULT;
      DriverStationErrors.reportWarning(
          String.format(
              "Elevador atascado: %.0f A en NEO 5 y %.0f A en NEO 6 sin moverse. Motores apagados;"
                  + " aprieta Menu (antes Start) para seguir. Prueba cada NEO en modo Utility.",
              inputs.leaderCurrentAmps, inputs.followerCurrentAmps),
          false);
    }

    switch (mode) {
      case PROFILED -> {
        double previousVelocity = setpoint.velocity;
        // [2027] Antes: setpoint = profile.calculate(0.02, setpoint, goal);
        // Ahora: se genera el perfil completo desde donde vamos hasta la meta y se toma el punto
        // que toca dentro de 0.02 s (el siguiente ciclo).
        var sample = TrapezoidProfile.generate(constraints, setpoint, goal).sampleAt(0.02);
        setpoint = new TrapezoidProfile.State(sample.position, sample.velocity);
        double acceleration = (setpoint.velocity - previousVelocity) / 0.02;
        io.setPositionSetpoint(setpoint.position, feedforward(setpoint.velocity, acceleration));
      }
      case MANUAL -> io.setVoltage(manualVolts + cfg.kG());
      case TEST -> {} // el comando probar() manda el voltaje
      case STOPPED_BY_FAULT -> io.stop();
    }

    carriage.setLength(Math.max(0.05, inputs.positionMeters));
    goalMarker.setLength(Math.max(0.05, goal.position));
    Telemetry.log("Elevador/Mecanismo", mechanism);

    Telemetry.log("Elevador/Altura (m)", inputs.positionMeters);
    // Vueltas del NEO 5 desde el 0: sirve para calibrar el sprocket (ver Constants).
    Telemetry.log(
        "Elevador/Rotaciones motor", inputs.positionMeters / cfg.metersPerMotorRotation());
    Telemetry.log("Elevador/Objetivo (m)", goal.position);
    Telemetry.log("Elevador/Setpoint perfil (m)", setpoint.position);
    Telemetry.log("Elevador/Velocidad (m/s)", inputs.velocityMps);
    Telemetry.log("Elevador/Volts", inputs.appliedVolts);
    Telemetry.log("Elevador/Corriente lider (A)", inputs.leaderCurrentAmps);
    Telemetry.log("Elevador/Corriente follower (A)", inputs.followerCurrentAmps);
    Telemetry.log("Elevador/Volts follower", inputs.followerAppliedVolts);
    Telemetry.log("Elevador/Falla lider (ID 5)", inputs.leaderFalla);
    Telemetry.log("Elevador/Falla follower (ID 6)", inputs.followerFalla);
    Telemetry.log("Elevador/NEO 5 contesta por CAN", inputs.leaderConfigOk);
    Telemetry.log("Elevador/NEO 6 contesta por CAN", inputs.followerConfigOk);
    Telemetry.log("Elevador/Velocidad NEO 6 (m/s)", inputs.followerVelocityMps);
    Telemetry.log("Elevador/Temp lider (C)", inputs.leaderTempCelsius);
    Telemetry.log("Elevador/Modo", mode.name());
    Telemetry.log("Elevador/En objetivo", isAtGoal());
  }
}
