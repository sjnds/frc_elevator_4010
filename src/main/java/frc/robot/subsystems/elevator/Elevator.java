package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.Elevator_constants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Subsistema del elevador (mismo estilo que Tank del mentor). */
public class Elevator extends SubsystemBase {

  private final ElevatorIO io;
  private double targetRot = 0.0;
  private boolean stalled = false;

  /** Detecta atasco: corriente alta + casi sin moverse durante STALL_TIME_S segundos. */
  private final Debouncer stallDebouncer =
      new Debouncer(STALL_TIME_S, Debouncer.DebounceType.kRising);

  public Elevator(ElevatorIO io) {
    this.io = io;
  }

  /** Ir a una posición (rotaciones). Se recorta a los límites por seguridad. */
  public void setTarget(double positionRot) {
    if (stalled) {
      return;
    }
    targetRot = MathUtil.clamp(positionRot, MIN_POSITION_ROT, MAX_POSITION_ROT);
    io.setPosition(targetRot, kG_VOLTS);
  }

  /** Mover a mano. percent va de -1 a 1 (por ejemplo, el joystick). */
  public void manual(double percent) {
    if (stalled) {
      io.stop();
      return;
    }
    double volts = MathUtil.applyDeadband(percent, 0.1) * MANUAL_MAX_VOLTS + kG_VOLTS;
    io.setVoltage(volts); // los soft limits del SPARK siguen activos en manual
  }

  /** Quedarse donde está (se usa al soltar el modo manual). */
  public void holdCurrentPosition() {
    setTarget(io.getPositionRot());
  }

  public boolean atTarget() {
    return Math.abs(io.getPositionRot() - targetRot) < TOLERANCE_ROT;
  }

  /** Marca la posición actual como 0. Úsalo solo con el elevador hasta abajo. */
  public void zeroEncoder() {
    io.resetEncoder(0.0);
    targetRot = 0.0;
    stalled = false;
  }

  public double getPositionRot() {
    return io.getPositionRot();
  }

  @Override
  public void periodic() {
    // Se llama cada 20 ms: aquí solo se lee y se revisa seguridad, nada que tarde.
    boolean highCurrentNoMovement =
        io.getLeaderCurrentAmps() > STALL_CURRENT_AMPS
            && Math.abs(io.getVelocityRpm()) < STALL_VELOCITY_RPM;
    if (stallDebouncer.calculate(highCurrentNoMovement) && !stalled) {
      stalled = true;
      io.stop();
      DriverStation.reportWarning("Elevador atascado: motores apagados. Revisa y re-zerea.", false);
    }

    SmartDashboard.putNumber("Elevador/Posicion (rot)", io.getPositionRot());
    SmartDashboard.putNumber("Elevador/Objetivo (rot)", targetRot);
    SmartDashboard.putNumber("Elevador/Error (rot)", targetRot - io.getPositionRot());
    SmartDashboard.putNumber("Elevador/Velocidad (rpm)", io.getVelocityRpm());
    SmartDashboard.putNumber("Elevador/Corriente lider (A)", io.getLeaderCurrentAmps());
    SmartDashboard.putNumber("Elevador/Corriente follower (A)", io.getFollowerCurrentAmps());
    SmartDashboard.putNumber("Elevador/Volts", io.getAppliedVolts());
    SmartDashboard.putBoolean("Elevador/En objetivo", atTarget());
    SmartDashboard.putBoolean("Elevador/Atascado", stalled);
  }
}
