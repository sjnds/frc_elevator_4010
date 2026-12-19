package frc.lib.motor.sim;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.SingleJointedArmSim;

/** Física lista para los mecanismos más comunes, usando los simuladores de WPILib. */
public final class SimPlants {
  private SimPlants() {}

  /** Elevador con gravedad. Posición en metros. */
  public static SimPlant elevator(
      DCMotor gearbox,
      double gearRatio,
      double carriageMassKg,
      double drumRadiusMeters,
      double minHeightMeters,
      double maxHeightMeters,
      double startHeightMeters) {
    ElevatorSim sim =
        new ElevatorSim(
            gearbox, gearRatio, carriageMassKg, drumRadiusMeters, minHeightMeters,
            maxHeightMeters, true, startHeightMeters);
    return new SimPlant() {
      @Override
      public void setInputVoltage(double volts) {
        sim.setInputVoltage(volts);
      }

      @Override
      public void update(double dt) {
        sim.update(dt);
      }

      @Override
      public double position() {
        return sim.getPosition();
      }

      @Override
      public double velocity() {
        return sim.getVelocity();
      }

      @Override
      public double currentAmps() {
        return Math.abs(sim.getMotorCurrent());
      }
    };
  }

  /**
   * Brazo o muñeca que gira con gravedad. Posición en radianes; 0 = horizontal, positivo hacia
   * arriba.
   */
  public static SimPlant arm(
      DCMotor gearbox,
      double gearRatio,
      double moiKgMetersSq,
      double armLengthMeters,
      double minAngleRad,
      double maxAngleRad,
      double startAngleRad) {
    SingleJointedArmSim sim =
        new SingleJointedArmSim(
            gearbox, gearRatio, moiKgMetersSq, armLengthMeters, minAngleRad, maxAngleRad, true,
            startAngleRad);
    return new SimPlant() {
      @Override
      public void setInputVoltage(double volts) {
        sim.setInputVoltage(volts);
      }

      @Override
      public void update(double dt) {
        sim.update(dt);
      }

      @Override
      public double position() {
        return sim.getAngle();
      }

      @Override
      public double velocity() {
        return sim.getVelocity();
      }

      @Override
      public double currentAmps() {
        return Math.abs(sim.getMotorCurrent());
      }
    };
  }

  /** Volante de lanzador. Velocidad en rad/s; la posición se integra. */
  public static SimPlant flywheel(DCMotor gearbox, double gearRatio, double moiKgMetersSq) {
    FlywheelSim sim =
        new FlywheelSim(
            Models.angularVelocityFromPhysicalConstants(gearbox, moiKgMetersSq, gearRatio), gearbox);
    return new SimPlant() {
      private double position = 0.0;

      @Override
      public void setInputVoltage(double volts) {
        sim.setInputVoltage(volts);
      }

      @Override
      public void update(double dt) {
        sim.update(dt);
        position += sim.getAngularVelocity() * dt;
      }

      @Override
      public double position() {
        return position;
      }

      @Override
      public double velocity() {
        return sim.getAngularVelocity();
      }

      @Override
      public double currentAmps() {
        return Math.abs(sim.getMotorCurrent());
      }
    };
  }

  /** Rodillos de intake o garra, en radianes del rodillo. Se puede trabar para simular una pieza. */
  public static Roller roller(DCMotor gearbox, double gearRatio, double moiKgMetersSq) {
    return new Roller(gearbox, gearRatio, moiKgMetersSq);
  }

  /** Rodillo simulado; {@link #setBlocked} imita una pieza que lo frena por completo. */
  public static final class Roller implements SimPlant {
    private final DCMotor gearbox;
    private final DCMotorSim sim;
    private double volts = 0.0;
    private boolean blocked = false;

    private Roller(DCMotor gearbox, double gearRatio, double moi) {
      this.gearbox = gearbox;
      this.sim =
          new DCMotorSim(Models.angularPositionFromPhysicalConstants(gearbox, moi, gearRatio), gearbox);
    }

    public void setBlocked(boolean blocked) {
      this.blocked = blocked;
      if (blocked) {
        sim.setAngularVelocity(0.0);
      }
    }

    @Override
    public void setInputVoltage(double volts) {
      this.volts = volts;
      sim.setInputVoltage(volts);
    }

    @Override
    public void update(double dt) {
      if (blocked) {
        sim.setAngularVelocity(0.0);
        return;
      }
      sim.update(dt);
    }

    @Override
    public double position() {
      return sim.getAngularPosition();
    }

    @Override
    public double velocity() {
      return blocked ? 0.0 : sim.getAngularVelocity();
    }

    @Override
    public double currentAmps() {
      return blocked ? Math.abs(gearbox.getCurrent(0.0, volts)) : Math.abs(sim.getMotorCurrent());
    }
  }
}
