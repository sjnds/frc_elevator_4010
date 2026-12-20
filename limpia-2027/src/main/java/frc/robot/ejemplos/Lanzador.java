package frc.robot.ejemplos;

import frc.lib.mechanism.RollerMechanism;
import frc.lib.mechanism.VelocityMechanism;
import frc.lib.motor.MotorConfig;
import frc.lib.motor.MotorIO;
import frc.lib.motor.PidGains;
import frc.lib.motor.rev.SparkMaxMotorIO;
import frc.lib.motor.sim.SimMotorIO;
import frc.lib.motor.sim.SimPlants;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;

/**
 * Ejemplo: lanzador de volante con alimentador. El volante usa {@link VelocityMechanism} con dos
 * NEO (líder + seguidor); el alimentador es un {@link RollerMechanism}. CAN ID de ejemplo.
 */
public class Lanzador {
  public static final MotorConfig VOLANTE_MOTOR =
      new MotorConfig("Volante", 30, false, 40, false, MotorConfig.angular(1.0), java.util.List.of())
          .withFollower(31, true);
  public static final MotorConfig ALIMENTADOR_MOTOR =
      MotorConfig.single("Alimentador", 32, false, 30, MotorConfig.angular(3.0));

  public static final PidGains VOLANTE_PID = new PidGains(0.05, 0.0, 0.0);
  /** kV = 12 V / velocidad libre del NEO (594 rad/s). */
  public static final VelocityMechanism.Config VOLANTE =
      new VelocityMechanism.Config("Volante", 0.1, 12.0 / 594.0, VelocityMechanism.rpm(100));
  public static final RollerMechanism.Config ALIMENTADOR =
      new RollerMechanism.Config("Alimentador", 6.0, 10.0, 0.0, 20.0, 5.0, 0.15);

  public final VelocityMechanism volante;
  public final RollerMechanism alimentador;

  public Lanzador(MotorIO volanteIO, MotorIO alimentadorIO) {
    volante = new VelocityMechanism(volanteIO, VOLANTE);
    alimentador = new RollerMechanism(alimentadorIO, ALIMENTADOR);
  }

  public static Lanzador real(CANPort bus) {
    return new Lanzador(
        new SparkMaxMotorIO(bus, VOLANTE_MOTOR, VOLANTE_PID),
        new SparkMaxMotorIO(bus, ALIMENTADOR_MOTOR, PidGains.ZERO));
  }

  public static Lanzador simulado() {
    return new Lanzador(
        new SimMotorIO(VOLANTE_MOTOR, VOLANTE_PID, SimPlants.flywheel(DCMotor.getNeo(2), 1.0, 0.002)),
        new SimMotorIO(
            ALIMENTADOR_MOTOR, PidGains.ZERO, SimPlants.roller(DCMotor.getNeo(1), 3.0, 0.0005)));
  }

  /** Acelera el volante; cuando llega a la velocidad, empuja la pieza medio segundo. */
  public Command disparar(double rpm) {
    double radPerSec = VelocityMechanism.rpm(rpm);
    return volante
        .runAt(radPerSec)
        .raceWith(
            Commands.waitUntil(volante.atSpeed).andThen(alimentador.soltar().withTimeout(0.5)))
        .withName("Disparar a " + rpm + " RPM");
  }
}
