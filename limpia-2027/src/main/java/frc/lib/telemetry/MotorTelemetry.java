package frc.lib.telemetry;

import frc.lib.motor.MotorInputs;
import org.wpilib.telemetry.Telemetry;

/**
 * Único lugar donde la librería publica datos de motores. Si la API de telemetría cambia otra vez,
 * solo se edita esta clase.
 */
public final class MotorTelemetry {
  private MotorTelemetry() {}

  public static void log(String prefix, MotorInputs in) {
    Telemetry.log(prefix + "/Posicion", in.position);
    Telemetry.log(prefix + "/Velocidad", in.velocity);
    Telemetry.log(prefix + "/Volts", in.appliedVolts);
    Telemetry.log(prefix + "/Corriente por motor (A)", in.currentAmps);
    Telemetry.log(prefix + "/Contesta por CAN", in.connected);
    Telemetry.log(prefix + "/Falla", in.fault);
    Telemetry.log(prefix + "/Temp max (C)", in.maxTempCelsius);
  }
}
