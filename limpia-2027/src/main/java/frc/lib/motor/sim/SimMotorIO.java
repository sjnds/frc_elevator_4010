package frc.lib.motor.sim;

import frc.lib.motor.ClosedLoopMotorIO;
import frc.lib.motor.MotorConfig;
import frc.lib.motor.MotorInputs;
import frc.lib.motor.PidGains;

/** {@link frc.lib.motor.MotorIO} simulado: mismo PID y límites que el real, física de WPILib. */
public class SimMotorIO extends ClosedLoopMotorIO {
  public static final double LOOP_SECONDS = 0.02;

  private final SimPlant plant;
  private double offset = 0.0;
  private double lastVolts = 0.0;
  private final boolean[] disconnected;

  public SimMotorIO(MotorConfig config, PidGains gains, SimPlant plant) {
    super(config, gains);
    this.plant = plant;
    this.disconnected = new boolean[config.motorCount()];
  }

  @Override
  protected void readSensors(MotorInputs inputs) {
    inputs.position = plant.position() - offset;
    inputs.velocity = plant.velocity();
    inputs.appliedVolts = lastVolts;
    inputs.maxTempCelsius = 25.0;
    double perMotor = plant.currentAmps() / inputs.motorCount();
    for (int i = 0; i < inputs.motorCount(); i++) {
      inputs.currentAmps[i] = disconnected[i] ? 0.0 : perMotor;
      inputs.connected[i] = !disconnected[i];
      inputs.fault[i] = false;
    }
  }

  @Override
  protected void writeVoltages(double[] volts) {
    double sum = 0.0;
    for (int i = 0; i < volts.length; i++) {
      sum += disconnected[i] ? 0.0 : volts[i];
    }
    lastVolts = volts[0];
    plant.setInputVoltage(sum / volts.length);
    plant.update(LOOP_SECONDS);
  }

  @Override
  public void resetPosition(double position) {
    offset = plant.position() - position;
  }

  /** Para pruebas: simula que un motor deja de contestar por CAN. */
  public void setDisconnected(int index, boolean value) {
    disconnected[index] = value;
  }

  public SimPlant plant() {
    return plant;
  }
}
