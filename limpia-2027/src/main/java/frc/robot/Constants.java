package frc.robot;

import org.wpilib.hardware.bus.CANPort;

public final class Constants {
  private Constants() {}

  public static final CANPort CAN_BUS = CANPort.CAN_S0;

  public static final int DRIVER_CONTROLLER_PORT = 0;

  public static final class TankConstants {
    private TankConstants() {}

    public static final int LEFT_FRONT_ID = 1;
    public static final boolean LEFT_FRONT_INVERTED = true;

    public static final int LEFT_BACK_ID = 2;
    public static final boolean LEFT_BACK_INVERTED = true;

    public static final int RIGHT_FRONT_ID = 3;
    public static final boolean RIGHT_FRONT_INVERTED = false;

    public static final int RIGHT_BACK_ID = 4;

    public static final boolean RIGHT_BACK_INVERTED = false;

    public static final boolean BRUSHED = true;

    public static final int CURRENT_LIMIT_AMPS = 40;

    public static final double MAX_DRIVE_VOLTS = 8.0;

    public static final double TURN_SCALE = 0.7;

    public static final double DEADBAND = 0.05;

    public static final double TEST_VOLTS = 3.0;
  }

  public static final class ElevatorConstants {
    private ElevatorConstants() {}

    public static final int LEFT_ID = 5;
    public static final boolean LEFT_INVERTED = true;
    public static final int RIGHT_ID = 6;

    public static final boolean RIGHT_INVERTED = true;

    public static final double GEAR_RATIO = 11.4545;

    public static final double SPROCKET_DIAMETER_METERS = 0.0446;

    public static final int STAGES = 1;

    public static final double MIN_HEIGHT_METERS = 0.0;

    public static final double MAX_HEIGHT_METERS = 1.33;

    public static final int CURRENT_LIMIT_AMPS = 30;

    public static final double kP = 20.0;
    public static final double kI = 0.0;
    public static final double kD = 0.5;

    public static final double kS = 0.30;

    public static final double kG = 0.45;

    public static final double kV = 10.2;

    public static final double kA = 0.045;

    public static final double MAX_VELOCITY_MPS = 0.8;

    public static final double MAX_ACCELERATION_MPS2 = 2.0;

    public static final double TOLERANCE_METERS = 0.02;

    public static final double MANUAL_MAX_VOLTS = 4.0;

    public static final double STALL_CURRENT_AMPS = 25.0;
    public static final double STALL_TIME_SECONDS = 0.5;

    public static final double TEST_VOLTS = 3.0;

    public static final double HEIGHT_LOW_METERS = 0.0;

    public static final double HEIGHT_FLOOR_PICKUP_METERS = 0.50;
    public static final double HEIGHT_MID_METERS = 0.65;
    public static final double HEIGHT_HIGH_METERS = 1.30;
  }

  public static final class IntakeConstants {
    private IntakeConstants() {}

    public static final int CAN_ID = 7;

    public static final boolean INVERTED = true;

    public static final double GEAR_RATIO = 1.0;
    public static final int CURRENT_LIMIT_AMPS = 30;

    public static final double INTAKE_VOLTS = 8.0;

    public static final double OUTTAKE_VOLTS = -6.0;

    public static final double HOLD_VOLTS = 1.0;

    public static final double TEST_VOLTS = 3.0;

    public static final double PIECE_CURRENT_AMPS = 20.0;

    public static final double PIECE_MAX_RPM = 1000.0;

    public static final double PIECE_TIME_SECONDS = 0.2;

    public static final double LENGTH_METERS = 0.41;
    public static final double WIDTH_METERS = 0.32;

    public static final double WHEEL_DIAMETER_METERS = 0.11;

    public static final double MOUNT_PLATE_METERS = 0.15;

    public static final double WHEELS_BOTTOM_AT_TOP_METERS = 0.90;

    public static final double HEAD_AT_TOP_METERS = 1.17;

    public static final double FLOOR_PICKUP_ELEVATOR_HEIGHT_METERS =
        1.36 - WHEELS_BOTTOM_AT_TOP_METERS + 0.04;

    public static final double MASS_KG = 3.2;

    public static final double CUBE_SIZE_METERS = 0.15;
  }
}
