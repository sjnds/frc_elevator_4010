package frc.lib.motor.rev;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.lib.motor.ClosedLoopMotorIO;
import frc.lib.motor.MotorConfig;
import frc.lib.motor.MotorInputs;
import frc.lib.motor.PidGains;
import org.wpilib.hardware.bus.CANPort;

/**
 * {@link frc.lib.motor.MotorIO} para SPARK MAX con NEO. Es la única clase de la librería que
 * importa REVLib: si el equipo cambia de controlador, se escribe otra clase como esta y nada más
 * cambia.
 *
 * <p>Cada SPARK recibe su propio voltaje (sin modo follower), igual que el elevador de ROBOT1, para
 * poder probar cada motor por separado.
 */
public class SparkMaxMotorIO extends ClosedLoopMotorIO {
  private final SparkMax[] sparks;
  private final boolean[] configOk;
  private final RelativeEncoder encoder;
  private final double factor;

  public SparkMaxMotorIO(CANPort bus, MotorConfig config, PidGains gains) {
    super(config, gains);
    this.factor = config.positionPerMotorRotation();
    int n = config.motorCount();
    sparks = new SparkMax[n];
    configOk = new boolean[n];
    sparks[0] = new SparkMax(bus, config.canId(), MotorType.kBrushless);
    configOk[0] = configure(sparks[0], config.inverted());
    for (int i = 1; i < n; i++) {
      MotorConfig.Follower f = config.followers().get(i - 1);
      sparks[i] = new SparkMax(bus, f.canId(), MotorType.kBrushless);
      configOk[i] = configure(sparks[i], f.inverted());
    }
    encoder = sparks[0].getEncoder();
  }

  private boolean configure(SparkMax spark, boolean inverted) {
    SparkMaxConfig c = new SparkMaxConfig();
    c.disableFollowerMode();
    c.idleMode(config.brake() ? IdleMode.kBrake : IdleMode.kCoast)
        .inverted(inverted)
        .smartCurrentLimit(config.currentLimitAmps())
        .voltageCompensation(12.0);
    c.softLimit.forwardSoftLimitEnabled(false).reverseSoftLimitEnabled(false);
    REVLibError r =
        spark.configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    return r == REVLibError.kOk;
  }

  @Override
  protected void readSensors(MotorInputs inputs) {
    inputs.position = encoder.getPosition().get() * factor;
    inputs.velocity = encoder.getVelocity().get() * factor / 60.0;
    inputs.appliedVolts = sparks[0].getAppliedOutput().get() * sparks[0].getBusVoltage().get();
    double maxTemp = 0.0;
    for (int i = 0; i < sparks.length; i++) {
      var current = sparks[i].getOutputCurrent();
      inputs.currentAmps[i] = current.get();
      inputs.connected[i] = configOk[i] && current.isValid();
      inputs.fault[i] = sparks[i].hasActiveFault().get();
      maxTemp = Math.max(maxTemp, sparks[i].getMotorTemperature().get());
    }
    inputs.maxTempCelsius = maxTemp;
  }

  @Override
  protected void writeVoltages(double[] volts) {
    for (int i = 0; i < sparks.length; i++) {
      sparks[i].setVoltage(volts[i]);
    }
  }

  @Override
  public void resetPosition(double position) {
    encoder.setPosition(position / factor);
  }
}
