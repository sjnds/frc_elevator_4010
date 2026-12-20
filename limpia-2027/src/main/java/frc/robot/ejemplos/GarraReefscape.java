package frc.robot.ejemplos;

import frc.lib.mechanism.Gravity;
import frc.lib.mechanism.PositionMechanism;
import frc.lib.mechanism.PositionMechanismConfig;
import frc.lib.mechanism.RollerMechanism;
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
import org.wpilib.simulation.SingleJointedArmSim;

/**
 * Ejemplo: garra estilo Reefscape 2025 armada solo con la librería.
 *
 * <p>Tres partes: una muñeca que gira ({@link PositionMechanism} con gravedad coseno), rodillos de
 * coral y rodillos de alga ({@link RollerMechanism}, detectan la pieza por corriente). Los CAN ID y
 * las medidas son de ejemplo: no corresponden a un robot real todavía.
 */
public class GarraReefscape {
  /** Ángulos de la muñeca en radianes; 0 = horizontal, positivo hacia arriba. */
  public enum Angulo {
    PISO(-0.6),
    L1(-0.2),
    L2_L3(0.6),
    L4(1.0),
    ALGA(0.0),
    GUARDADA(1.4);

    public final double radianes;

    Angulo(double radianes) {
      this.radianes = radianes;
    }
  }

  public static final int MUNECA_ID = 20;
  public static final int CORAL_ID = 21;
  public static final int ALGA_ID = 22;

  static final double MUNECA_REDUCCION = 45.0;
  static final double MUNECA_LARGO_M = 0.30;
  static final double MUNECA_MASA_KG = 3.0;

  public static final MotorConfig MUNECA_MOTOR =
      MotorConfig.single("Muneca", MUNECA_ID, false, 40, MotorConfig.angular(MUNECA_REDUCCION));
  public static final MotorConfig CORAL_MOTOR =
      MotorConfig.single("Coral", CORAL_ID, false, 25, MotorConfig.angular(5.0));
  public static final MotorConfig ALGA_MOTOR =
      MotorConfig.single("Alga", ALGA_ID, true, 30, MotorConfig.angular(4.0));

  public static final PidGains MUNECA_PID = new PidGains(8.0, 0.0, 0.2);

  public static final PositionMechanismConfig MUNECA =
      PositionMechanismConfig.builder("Muneca")
          .limits(-0.8, 1.6)
          .startAt(Angulo.GUARDADA.radianes)
          .motion(6.0, 12.0)
          .tolerance(0.04)
          .feedforward(0.1, 0.45, 0.91, 0.02)
          .gravity(Gravity.COSINE)
          .manualMaxVolts(3.0)
          .stall(35.0, 0.05, 0.5)
          .build();

  public static final RollerMechanism.Config CORAL =
      new RollerMechanism.Config("Coral", 6.0, -8.0, 0.8, 15.0, 5.0, 0.15);
  public static final RollerMechanism.Config ALGA =
      new RollerMechanism.Config("Alga", 8.0, -12.0, 1.5, 25.0, 5.0, 0.2);

  public final PositionMechanism muneca;
  public final RollerMechanism coral;
  public final RollerMechanism alga;

  public GarraReefscape(MotorIO munecaIO, MotorIO coralIO, MotorIO algaIO) {
    muneca = new PositionMechanism(munecaIO, MUNECA);
    coral = new RollerMechanism(coralIO, CORAL);
    alga = new RollerMechanism(algaIO, ALGA);
  }

  /** La garra con SPARK MAX reales. */
  public static GarraReefscape real(CANPort bus) {
    return new GarraReefscape(
        new SparkMaxMotorIO(bus, MUNECA_MOTOR, MUNECA_PID),
        new SparkMaxMotorIO(bus, CORAL_MOTOR, PidGains.ZERO),
        new SparkMaxMotorIO(bus, ALGA_MOTOR, PidGains.ZERO));
  }

  /** Piezas simuladas, expuestas para que las pruebas puedan "meter" una pieza. */
  public record Simulacion(GarraReefscape garra, SimPlants.Roller coral, SimPlants.Roller alga) {}

  public static Simulacion simulada() {
    SimPlants.Roller coralSim = SimPlants.roller(DCMotor.getNeo550(1), 5.0, 0.0002);
    SimPlants.Roller algaSim = SimPlants.roller(DCMotor.getNeo(1), 4.0, 0.0008);
    GarraReefscape garra =
        new GarraReefscape(
            new SimMotorIO(
                MUNECA_MOTOR,
                MUNECA_PID,
                SimPlants.arm(
                    DCMotor.getNeo(1),
                    MUNECA_REDUCCION,
                    SingleJointedArmSim.estimateMOI(MUNECA_LARGO_M, MUNECA_MASA_KG),
                    MUNECA_LARGO_M,
                    MUNECA.minPosition(),
                    MUNECA.maxPosition(),
                    MUNECA.startPosition())),
            new SimMotorIO(CORAL_MOTOR, PidGains.ZERO, coralSim),
            new SimMotorIO(ALGA_MOTOR, PidGains.ZERO, algaSim));
    return new Simulacion(garra, coralSim, algaSim);
  }

  /** Baja la muñeca al piso, agarra coral hasta tenerlo y la vuelve a guardar. */
  public Command agarrarCoral() {
    return Commands.sequence(
            muneca.goTo(Angulo.PISO.radianes),
            coral.agarrarHastaTener(),
            muneca.goTo(Angulo.GUARDADA.radianes))
        .withName("Agarrar coral");
  }

  /** Pone la muñeca en el ángulo del nivel y suelta el coral medio segundo. */
  public Command anotarCoral(Angulo nivel) {
    return Commands.sequence(muneca.goTo(nivel.radianes), coral.soltar().withTimeout(0.5))
        .withName("Anotar coral en " + nivel);
  }

  /** Muñeca horizontal y rodillos de alga hasta tenerla. */
  public Command agarrarAlga() {
    return Commands.sequence(muneca.goTo(Angulo.ALGA.radianes), alga.agarrarHastaTener())
        .withName("Agarrar alga");
  }

  public Command lanzarAlga() {
    return alga.soltar().withTimeout(0.4).withName("Lanzar alga");
  }
}
