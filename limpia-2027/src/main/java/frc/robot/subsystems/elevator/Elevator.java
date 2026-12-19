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

public class Elevator extends SubsystemBase {
  private enum Mode {
    PROFILED,
    MANUAL,
    TEST,
    STOPPED_BY_FAULT
  }

  private final ElevatorIO io;
  private final ElevatorConfig cfg;
  private final ElevatorIO.ElevatorIOInputs inputs = new ElevatorIO.ElevatorIOInputs();

  private final TrapezoidProfile.Constraints constraints;
  private TrapezoidProfile.State setpoint = new TrapezoidProfile.State();
  private TrapezoidProfile.State goal = new TrapezoidProfile.State();

  private Mode mode = Mode.PROFILED;
  private double manualVolts = 0.0;
  private final Debouncer stallDebouncer;

  private final Mechanism2d mechanism = new Mechanism2d(1.0, 2.0);
  private final MechanismLigament2d carriage;
  private final MechanismLigament2d goalMarker;

  public final Trigger atGoal = new Trigger(this::isAtGoal);

  public Elevator(ElevatorIO io, ElevatorConfig cfg) {
    this.io = io;
    this.cfg = cfg;
    this.constraints =
        new TrapezoidProfile.Constraints(cfg.maxVelocityMps(), cfg.maxAccelerationMps2());
    this.stallDebouncer = new Debouncer(cfg.stallTimeSeconds(), Debouncer.DebounceType.RISING);

    carriage =
        mechanism
            .getRoot("base", 0.4, 0.1)
            .append(new MechanismLigament2d("carro", 0.05, 90, 10, new Color8Bit(255, 160, 0)));
    goalMarker =
        mechanism
            .getRoot("objetivo", 0.6, 0.1)
            .append(new MechanismLigament2d("objetivo", 0.05, 90, 4, new Color8Bit(0, 200, 255)));
  }

  public Command goTo(ElevatorHeight height) {
    return goTo(height.meters).withName("Elevador a " + height);
  }

  public Command goTo(double heightMeters) {
    return runOnce(() -> setGoal(heightMeters)).andThen(Commands.waitUntil(atGoal));
  }

  public double getHeightMeters() {
    return inputs.positionMeters;
  }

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

  private void setGoal(double heightMeters) {
    if (mode == Mode.STOPPED_BY_FAULT) {
      return;
    }
    goal = new TrapezoidProfile.State(cfg.clampHeight(heightMeters), 0.0);
    mode = Mode.PROFILED;
  }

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

  private double feedforward(double velocity, double acceleration) {
    return cfg.kS() * Math.signum(velocity)
        + cfg.kG()
        + cfg.kV() * velocity
        + cfg.kA() * acceleration;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    if (RobotState.isDisabled()) {
      resetProfileTo(inputs.positionMeters);
      if (mode == Mode.MANUAL) {
        mode = Mode.PROFILED;
      }
    }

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
        var sample = TrapezoidProfile.generate(constraints, setpoint, goal).sampleAt(0.02);
        setpoint = new TrapezoidProfile.State(sample.position, sample.velocity);
        double acceleration = (setpoint.velocity - previousVelocity) / 0.02;
        io.setPositionSetpoint(setpoint.position, feedforward(setpoint.velocity, acceleration));
      }
      case MANUAL -> io.setVoltage(manualVolts + cfg.kG());
      case TEST -> {}
      case STOPPED_BY_FAULT -> io.stop();
    }

    carriage.setLength(Math.max(0.05, inputs.positionMeters));
    goalMarker.setLength(Math.max(0.05, goal.position));
    Telemetry.log("Elevador/Mecanismo", mechanism);

    Telemetry.log("Elevador/Altura (m)", inputs.positionMeters);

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
