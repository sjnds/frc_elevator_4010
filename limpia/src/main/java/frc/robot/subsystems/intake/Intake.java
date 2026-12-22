package frc.robot.subsystems.intake;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.IntakeConstants;
import java.util.function.BooleanSupplier;

public class Intake extends SubsystemBase {
  private final IntakeIO io;
  private final IntakeIO.IntakeIOInputs inputs = new IntakeIO.IntakeIOInputs();
  private final Debouncer pieceDebouncer =
      new Debouncer(IntakeConstants.PIECE_TIME_SECONDS, Debouncer.DebounceType.kRising);
  private boolean hasPiece = false;
  private boolean intaking = false;

  public final Trigger tienePieza = new Trigger(() -> hasPiece);

  public Intake(IntakeIO io) {
    this.io = io;

    setDefaultCommand(
        run(() -> io.setVoltage(hasPiece ? IntakeConstants.HOLD_VOLTS : 0.0))
            .withName("Intake sostener"));
  }

  public Command agarrar() {
    return startRun(
            () -> intaking = true,
            () -> io.setVoltage(hasPiece ? IntakeConstants.HOLD_VOLTS : IntakeConstants.INTAKE_VOLTS))
        .finallyDo(() -> intaking = false)
        .withName("Intake agarrar");
  }

  public Command soltar() {
    return startRun(() -> hasPiece = false, () -> io.setVoltage(IntakeConstants.OUTTAKE_VOLTS))
        .withName("Intake soltar");
  }

  public Command soltarCuando(BooleanSupplier listo) {
    return run(() -> io.setVoltage(hasPiece ? IntakeConstants.HOLD_VOLTS : 0.0))
        .until(listo)
        .andThen(soltar())
        .withName("Intake soltar cuando este listo");
  }

  public Command probar(double volts) {
    return run(() -> io.setVoltage(volts)).finallyDo(io::stop).withName("Intake prueba");
  }

  public boolean hasPiece() {
    return hasPiece;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    boolean atorado =
        intaking
            && inputs.currentAmps > IntakeConstants.PIECE_CURRENT_AMPS
            && Math.abs(inputs.velocityRpm) < IntakeConstants.PIECE_MAX_RPM;
    if (pieceDebouncer.calculate(atorado)) {
      hasPiece = true;
    }
    SmartDashboard.putBoolean("Intake/Tiene pieza", hasPiece);
    SmartDashboard.putNumber("Intake/Volts", inputs.appliedVolts);
    SmartDashboard.putNumber("Intake/Amperes", inputs.currentAmps);
    SmartDashboard.putNumber("Intake/RPM", inputs.velocityRpm);

    SmartDashboard.putNumber(
        "Intake/Velocidad rueda (m/s)",
        inputs.velocityRpm / IntakeConstants.GEAR_RATIO
            * Math.PI * IntakeConstants.WHEEL_DIAMETER_METERS / 60.0);
    SmartDashboard.putNumber("Intake/Temp (C)", inputs.tempCelsius);
    SmartDashboard.putBoolean("Intake/NEO contesta por CAN", inputs.configOk);
  }
}
