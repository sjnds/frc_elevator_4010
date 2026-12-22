package frc.robot.subsystems.tanque;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants;

/**
 * IO real del tanque: 4 SPARK MAX. NO se usa el modo follower: el Systemcore manda el voltaje a
 * cada motor y cada uno tiene su propia inversión (de {@link frc.robot.Constants}). Así no hay
 * dudas de "invertido respecto a quién".
 */
public class TankIOSparkMax implements TankIO {

  private final SparkMax[] sparks = new SparkMax[4];
  private final boolean brushed;
  private final boolean[] configOk = new boolean[4];

  // Crea y configura los 4 SPARK MAX. No usa modo follower: cada motor recibe su voltaje directo
  // y tiene SU propia inversión (de Constants). kBrushed porque son CIM con escobillas.
  public TankIOSparkMax(TankConfig cfg) {
    brushed = cfg.brushed();
    MotorType type = brushed ? MotorType.kBrushed : MotorType.kBrushless;
    TankMotor[] motores = cfg.motores();
    for (int i = 0; i < 4; i++) {
      // [2027] REVLib 2027 pide primero el bus CAN (el Systemcore tiene cinco buses).
      sparks[i] = new SparkMax(Constants.CAN_BUS, motores[i].canId(), type);
      SparkMaxConfig c = new SparkMaxConfig();
      c.idleMode(IdleMode.kBrake)
          .smartCurrentLimit(cfg.currentLimitAmps())
          .voltageCompensation(12.0)
          .inverted(motores[i].invertido());
      // Borra cualquier "follower" que se haya guardado antes con REV Hardware Client.
      c.disableFollowerMode();
      // kResetSafeParameters: primero regresa el SPARK a fábrica, luego aplica esta config;
      // kPersistParameters: la guarda (Burn Flash) para que quede igual al apagar.
      configOk[i] =
          sparks[i].configure(c, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
              == REVLibError.kOk;
    }
  }

  // Lee volts (salida × batería), amperes y fallas de cada uno de los 4 motores.
  // [2027] En REVLib 2027 cada lectura regresa un Signal (valor + si es reciente), no un número.
  // .get() saca el último valor. .isValid() dice si el SPARK sí mandó ese dato hace poco: si el
  // cable CAN se suelta, isValid() se vuelve false. Lo usamos para "Contesta por CAN".
  @Override
  public void updateInputs(TankIOInputs inputs) {
    for (int i = 0; i < 4; i++) {
      inputs.motorVolts[i] = sparks[i].getAppliedOutput().get() * sparks[i].getBusVoltage().get();
      inputs.motorAmps[i] = sparks[i].getOutputCurrent().get();
      inputs.motorFalla[i] = sparks[i].hasActiveFault().get();
      inputs.motorConfigOk[i] = configOk[i] && sparks[i].getOutputCurrent().isValid();
    }
    inputs.leftAppliedVolts = inputs.motorVolts[0];
    inputs.rightAppliedVolts = inputs.motorVolts[2];
    inputs.leftCurrentAmps = inputs.motorAmps[0] + inputs.motorAmps[1];
    inputs.rightCurrentAmps = inputs.motorAmps[2] + inputs.motorAmps[3];
    if (!brushed) {
      inputs.leftPositionMeters = sparks[0].getEncoder().getPosition().get();
      inputs.rightPositionMeters = sparks[2].getEncoder().getPosition().get();
    }
  }

  // Mismo voltaje a los 2 motores de cada lado. setVoltage compensa la batería: 6 V son 6 V
  // aunque la batería esté en 12.5 V o en 11.8 V.
  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    sparks[0].setVoltage(leftVolts);
    sparks[1].setVoltage(leftVolts);
    sparks[2].setVoltage(rightVolts);
    sparks[3].setVoltage(rightVolts);
  }

  // Prueba: voltaje a un solo motor y 0 a los demás.
  @Override
  public void setMotorVoltage(int indice, double volts) {
    for (int i = 0; i < 4; i++) {
      sparks[i].setVoltage(i == indice ? volts : 0.0);
    }
  }
}
