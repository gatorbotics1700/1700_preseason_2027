// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.*;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.util.RobotConfigLoader;

/**
 * This class defines the runtime mode used by AdvantageKit and loads robot-specific configuration
 * based on the roboRIO serial number. The mode is always "real" when running on a roboRIO. Change
 * the value of "simMode" to switch between "sim" (physics sim) and "replay" (log replay from a
 * file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  // Robot identification
  public static final String ROBOT_SERIAL_NUMBER;

  static {
    // Load configuration based on roboRIO serial number (auto-loads on first access)
    ROBOT_SERIAL_NUMBER = RobotConfigLoader.getSerialNumber();
  }

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final int KRAKEN_TICKS_PER_REV = 2048;

  public static final class TunerConstants {
    // Both sets of gains need to be tuned to your individual robot.

    // The steer motor uses any SwerveModule.SteerRequestType control request with the
    // output type specified by SwerveModuleConstants.SteerMotorClosedLoopOutput
    private static final Slot0Configs steerGains =
        new Slot0Configs()
            .withKP(RobotConfigLoader.getDouble("tuner.steer_kp"))
            .withKI(RobotConfigLoader.getDouble("tuner.steer_ki"))
            .withKD(RobotConfigLoader.getDouble("tuner.steer_kd"))
            .withKS(RobotConfigLoader.getDouble("tuner.steer_ks"))
            .withKV(RobotConfigLoader.getDouble("tuner.steer_kv"))
            .withKA(RobotConfigLoader.getDouble("tuner.steer_ka"))
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
    // When using closed-loop control, the drive motor uses the control
    // output type specified by SwerveModuleConstants.DriveMotorClosedLoopOutput
    private static final Slot0Configs driveGains =
        new Slot0Configs()
            .withKP(RobotConfigLoader.getDouble("tuner.drive_kp"))
            .withKI(RobotConfigLoader.getDouble("tuner.drive_ki"))
            .withKD(RobotConfigLoader.getDouble("tuner.drive_kd"))
            .withKS(RobotConfigLoader.getDouble("tuner.drive_ks"))
            .withKV(RobotConfigLoader.getDouble("tuner.drive_kv"))
            .withKA(RobotConfigLoader.getDouble("tuner.drive_ka"));

    // The closed-loop output type to use for the steer motors;
    // This affects the PID/FF gains for the steer motors
    private static final ClosedLoopOutputType kSteerClosedLoopOutput = ClosedLoopOutputType.Voltage;
    // The closed-loop output type to use for the drive motors;
    // This affects the PID/FF gains for the drive motors
    private static final ClosedLoopOutputType kDriveClosedLoopOutput = ClosedLoopOutputType.Voltage;

    // The type of motor used for the drive motor
    private static final DriveMotorArrangement kDriveMotorType =
        DriveMotorArrangement.TalonFX_Integrated;
    // The type of motor used for the drive motor
    private static final SteerMotorArrangement kSteerMotorType =
        SteerMotorArrangement.TalonFX_Integrated;

    // The remote sensor feedback type to use for the steer motors;
    // When not Pro-licensed, Fused*/Sync* automatically fall back to Remote*
    private static final SteerFeedbackType kSteerFeedbackType = SteerFeedbackType.FusedCANcoder;

    // The stator current at which the wheels start to slip;
    // This needs to be tuned to your individual robot
    private static final Current kSlipCurrent =
        Amps.of(RobotConfigLoader.getDouble("tuner.slip_current_amps"));

    // Initial configs for the drive and steer motors and the azimuth encoder; these cannot be null.
    // Some configs will be overwritten; check the `with*InitialConfigs()` API documentation.
    private static final TalonFXConfiguration driveInitialConfigs = new TalonFXConfiguration();
    private static final TalonFXConfiguration steerInitialConfigs =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    // Swerve azimuth does not require much torque output, so we can set a
                    // relatively
                    // low
                    // stator current limit to help avoid brownouts without impacting performance.
                    .withStatorCurrentLimit(
                        Amps.of(RobotConfigLoader.getDouble("tuner.stator_current_limit_amps")))
                    .withStatorCurrentLimitEnable(true));
    private static final CANcoderConfiguration encoderInitialConfigs = new CANcoderConfiguration();
    // Configs for the Pigeon 2; leave this null to skip applying Pigeon 2 configs
    private static final Pigeon2Configuration pigeonConfigs = null;

    // CAN bus that the devices are located on;
    // All swerve devices must share the same CAN bus
    public static final CANBus driveCANBus =
        new CANBus(
            RobotConfigLoader.getString("tuner.drive_canbus_name").equals("null")
                ? ""
                : RobotConfigLoader.getString("tuner.drive_canbus_name"),
            "U/logs");

    // Mechanism CAN bus - reuses driveCANBus if they're the same physical bus
    public static final CANBus mechCANBus;

    static {
      String driveBusName = driveCANBus.getName();
      String mechBusName =
          RobotConfigLoader.getString("tuner.mech_canbus_name").equals("null")
              ? ""
              : RobotConfigLoader.getString("tuner.mech_canbus_name");

      // If both buses have the same name, reuse the same object
      if (driveBusName.equals(mechBusName)) {
        mechCANBus = driveCANBus;
      } else {
        mechCANBus = new CANBus(mechBusName, "./logs/example.hoot");
      }
    }

    // Theoretical free speed (m/s) at 12 V applied output;
    // This needs to be tuned to your individual robot
    public static final LinearVelocity kSpeedAt12Volts =
        MetersPerSecond.of(RobotConfigLoader.getDouble("tuner.speed_at_12_volts_meters_per_sec"));

    // Every 1 rotation of the azimuth results in kCoupleRatio drive motor turns;
    // This may need to be tuned to your individual robot
    private static final double kCoupleRatio = RobotConfigLoader.getDouble("tuner.couple_ratio");

    private static final double kDriveGearRatio =
        RobotConfigLoader.getDouble("tuner.drive_gear_ratio");
    private static final double kSteerGearRatio =
        RobotConfigLoader.getDouble("tuner.steer_gear_ratio");
    private static final Distance kWheelRadius =
        Inches.of(RobotConfigLoader.getDouble("tuner.wheel_radius_inches"));

    private static final boolean kInvertLeftSide = false;
    private static final boolean kInvertRightSide = true;

    private static final int kPigeonId = RobotConfigLoader.getInt("tuner.pigeon_id");

    // These are only used for simulation
    private static final MomentOfInertia kSteerInertia = KilogramSquareMeters.of(0.01);
    private static final MomentOfInertia kDriveInertia = KilogramSquareMeters.of(0.01);
    // Simulated voltage necessary to overcome friction
    private static final Voltage kSteerFrictionVoltage = Volts.of(0.2);
    private static final Voltage kDriveFrictionVoltage = Volts.of(0.2);

    public static final SwerveDrivetrainConstants DrivetrainConstants =
        new SwerveDrivetrainConstants()
            .withCANBusName(driveCANBus.getName())
            .withPigeon2Id(kPigeonId)
            .withPigeon2Configs(pigeonConfigs);

    private static final SwerveModuleConstantsFactory<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        ConstantCreator =
            new SwerveModuleConstantsFactory<
                    TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
                .withDriveMotorGearRatio(kDriveGearRatio)
                .withSteerMotorGearRatio(kSteerGearRatio)
                .withCouplingGearRatio(kCoupleRatio)
                .withWheelRadius(kWheelRadius)
                .withSteerMotorGains(steerGains)
                .withDriveMotorGains(driveGains)
                .withSteerMotorClosedLoopOutput(kSteerClosedLoopOutput)
                .withDriveMotorClosedLoopOutput(kDriveClosedLoopOutput)
                .withSlipCurrent(kSlipCurrent)
                .withSpeedAt12Volts(kSpeedAt12Volts)
                .withDriveMotorType(kDriveMotorType)
                .withSteerMotorType(kSteerMotorType)
                .withFeedbackSource(kSteerFeedbackType)
                .withDriveMotorInitialConfigs(driveInitialConfigs)
                .withSteerMotorInitialConfigs(steerInitialConfigs)
                .withEncoderInitialConfigs(encoderInitialConfigs)
                .withSteerInertia(kSteerInertia)
                .withDriveInertia(kDriveInertia)
                .withSteerFrictionVoltage(kSteerFrictionVoltage)
                .withDriveFrictionVoltage(kDriveFrictionVoltage);

    // Front Left
    private static final int kFrontLeftDriveMotorId =
        RobotConfigLoader.getInt("tuner.front_left_drive_motor_id");
    private static final int kFrontLeftSteerMotorId =
        RobotConfigLoader.getInt("tuner.front_left_steer_motor_id");
    private static final int kFrontLeftEncoderId =
        RobotConfigLoader.getInt("tuner.front_left_encoder_id");
    private static final Angle kFrontLeftEncoderOffset =
        Rotations.of(RobotConfigLoader.getDouble("tuner.front_left_encoder_offset_rotations"));
    private static final boolean kFrontLeftSteerMotorInverted =
        RobotConfigLoader.getBoolean("tuner.front_left_steer_motor_inverted");
    private static final boolean kFrontLeftEncoderInverted =
        RobotConfigLoader.getBoolean("tuner.front_left_steer_encoder_inverted");

    private static final Distance kFrontLeftXPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.front_left_pos.x_inches"));
    private static final Distance kFrontLeftYPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.front_left_pos.y_inches"));

    // Front Right
    private static final int kFrontRightDriveMotorId =
        RobotConfigLoader.getInt("tuner.front_right_drive_motor_id");
    private static final int kFrontRightSteerMotorId =
        RobotConfigLoader.getInt("tuner.front_right_steer_motor_id");
    private static final int kFrontRightEncoderId =
        RobotConfigLoader.getInt("tuner.front_right_encoder_id");
    private static final Angle kFrontRightEncoderOffset =
        Rotations.of(RobotConfigLoader.getDouble("tuner.front_right_encoder_offset_rotations"));
    private static final boolean kFrontRightSteerMotorInverted =
        RobotConfigLoader.getBoolean("tuner.front_right_steer_motor_inverted");
    private static final boolean kFrontRightEncoderInverted =
        RobotConfigLoader.getBoolean("tuner.front_right_steer_encoder_inverted");

    private static final Distance kFrontRightXPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.front_right_pos.x_inches"));
    private static final Distance kFrontRightYPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.front_right_pos.y_inches"));

    // Back Left
    private static final int kBackLeftDriveMotorId =
        RobotConfigLoader.getInt("tuner.back_left_drive_motor_id");
    private static final int kBackLeftSteerMotorId =
        RobotConfigLoader.getInt("tuner.back_left_steer_motor_id");
    private static final int kBackLeftEncoderId =
        RobotConfigLoader.getInt("tuner.back_left_encoder_id");
    private static final Angle kBackLeftEncoderOffset =
        Rotations.of(RobotConfigLoader.getDouble("tuner.back_left_encoder_offset_rotations"));
    private static final boolean kBackLeftSteerMotorInverted =
        RobotConfigLoader.getBoolean("tuner.back_left_steer_motor_inverted");
    private static final boolean kBackLeftEncoderInverted =
        RobotConfigLoader.getBoolean("tuner.back_left_steer_encoder_inverted");

    private static final Distance kBackLeftXPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.back_left_pos.x_inches"));
    private static final Distance kBackLeftYPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.back_left_pos.y_inches"));

    // Back Right
    private static final int kBackRightDriveMotorId =
        RobotConfigLoader.getInt("tuner.back_right_drive_motor_id");
    private static final int kBackRightSteerMotorId =
        RobotConfigLoader.getInt("tuner.back_right_steer_motor_id");
    private static final int kBackRightEncoderId =
        RobotConfigLoader.getInt("tuner.back_right_encoder_id");
    private static final Angle kBackRightEncoderOffset =
        Rotations.of(RobotConfigLoader.getDouble("tuner.back_right_encoder_offset_rotations"));
    private static final boolean kBackRightSteerMotorInverted =
        RobotConfigLoader.getBoolean("tuner.back_right_steer_motor_inverted");
    private static final boolean kBackRightEncoderInverted =
        RobotConfigLoader.getBoolean("tuner.back_right_steer_encoder_inverted");

    private static final Distance kBackRightXPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.back_right_pos.y_inches"));
    private static final Distance kBackRightYPos =
        Inches.of(RobotConfigLoader.getDouble("tuner.back_right_pos.y_inches"));

    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        FrontLeft =
            ConstantCreator.createModuleConstants(
                kFrontLeftSteerMotorId,
                kFrontLeftDriveMotorId,
                kFrontLeftEncoderId,
                kFrontLeftEncoderOffset,
                kFrontLeftXPos,
                kFrontLeftYPos,
                kInvertLeftSide,
                kFrontLeftSteerMotorInverted,
                kFrontLeftEncoderInverted);
    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        FrontRight =
            ConstantCreator.createModuleConstants(
                kFrontRightSteerMotorId,
                kFrontRightDriveMotorId,
                kFrontRightEncoderId,
                kFrontRightEncoderOffset,
                kFrontRightXPos,
                kFrontRightYPos,
                kInvertRightSide,
                kFrontRightSteerMotorInverted,
                kFrontRightEncoderInverted);
    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        BackLeft =
            ConstantCreator.createModuleConstants(
                kBackLeftSteerMotorId,
                kBackLeftDriveMotorId,
                kBackLeftEncoderId,
                kBackLeftEncoderOffset,
                kBackLeftXPos,
                kBackLeftYPos,
                kInvertLeftSide,
                kBackLeftSteerMotorInverted,
                kBackLeftEncoderInverted);
    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        BackRight =
            ConstantCreator.createModuleConstants(
                kBackRightSteerMotorId,
                kBackRightDriveMotorId,
                kBackRightEncoderId,
                kBackRightEncoderOffset,
                kBackRightXPos,
                kBackRightYPos,
                kInvertRightSide,
                kBackRightSteerMotorInverted,
                kBackRightEncoderInverted);
  }

  public static final class VisionConstants {
    // AprilTag layout
    public static final AprilTagFieldLayout APRIL_TAG_LAYOUT =
        AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

    // Basic filtering thresholds
    public static double MAX_AMBIGUITY = RobotConfigLoader.getDouble("photonvision.max_ambiguity");
    public static double MAX_Z_ERROR = RobotConfigLoader.getDouble("photonvision.max_z_error");

    // Standard deviation baselines, for 1 meter distance and 1 tag
    // (Adjusted automatically based on distance and # of tags)
    public static double LINEAR_STD_DEV_BASELINE =
        RobotConfigLoader.getDouble("photonvision.linear_std_dev_baseline"); // Meters
    public static double ANGULAR_STD_DEV_BASELINE =
        RobotConfigLoader.getDouble("photonvision.angular_std_dev_baseline"); // Radians

    // How many cameras this robot has. Robots differ, so each config file sets its own count,
    // then lists one numbered block of keys per camera (0, 1, 2, ...).
    public static final int NUMBER_OF_CAMERAS =
        RobotConfigLoader.getInt("photonvision.camera.count");

    // Camera names, must match names configured on coprocessor. Index i is camera i.
    public static final String[] CAMERA_NAMES = loadCameraNames();

    // Where each camera sits on the robot. Index i is camera i.
    public static final Transform3d[] ROBOT_TO_CAMERA_TRANSFORMS_ARRAY = loadCameraTransforms();

    // Standard deviation multipliers for each camera. Index i is camera i.
    // (Adjust to trust some cameras more than others)
    public static final double[] CAMERA_STD_DEV_FACTORS = loadCameraStdDevFactors();

    // Multipliers to apply for PhotonVision multitag observations
    public static double LINEAR_STD_DEV_MULTITAG_FACTOR =
        RobotConfigLoader.getDouble(
            "photonvision.linear_std_dev_multitag_factor"); // More stable than single tag
    public static double ANGULAR_STD_DEV_MULTITAG_FACTOR =
        RobotConfigLoader.getDouble("photonvision.angular_std_dev_multitag_factor");

    public static final double OBJECT_DETECTION_TARGET_ANGLE_SCALAR =
        1.28054; // see comment in getDetectedObjectPose() in Vision.java

    /** Reads each camera's name from the config file, for example photonvision.camera.0.name. */
    private static String[] loadCameraNames() {
      String[] names = new String[NUMBER_OF_CAMERAS];
      for (int i = 0; i < NUMBER_OF_CAMERAS; i++) {
        names[i] = RobotConfigLoader.getString("photonvision.camera." + i + ".name");
      }
      return names;
    }

    /** Reads where each camera sits, for example photonvision.robot_to_camera_0.x_meters. */
    private static Transform3d[] loadCameraTransforms() {
      Transform3d[] transforms = new Transform3d[NUMBER_OF_CAMERAS];
      for (int i = 0; i < NUMBER_OF_CAMERAS; i++) {
        String prefix = "photonvision.robot_to_camera_" + i + ".";
        transforms[i] =
            createRobotToCameraTransform(
                RobotConfigLoader.getDouble(prefix + "x_meters"),
                RobotConfigLoader.getDouble(prefix + "y_meters"),
                RobotConfigLoader.getDouble(prefix + "z_meters"),
                RobotConfigLoader.getDouble(prefix + "roll_degrees"),
                RobotConfigLoader.getDouble(prefix + "pitch_degrees"),
                RobotConfigLoader.getDouble(prefix + "yaw_degrees"));
      }
      return transforms;
    }

    /** Reads how much to trust each camera, for example photonvision.camera0_std_dev_factor. */
    private static double[] loadCameraStdDevFactors() {
      double[] factors = new double[NUMBER_OF_CAMERAS];
      for (int i = 0; i < NUMBER_OF_CAMERAS; i++) {
        factors[i] = RobotConfigLoader.getDouble("photonvision.camera" + i + "_std_dev_factor");
      }
      return factors;
    }

    /** Turns a camera's position and angles into the robot-to-camera transform. */
    public static Transform3d createRobotToCameraTransform(
        double xMeters,
        double yMeters,
        double zMeters,
        double rollDegrees,
        double pitchDegrees,
        double yawDegrees) {
      // Apply yaw first, then roll and pitch around the camera's own turned axes.
      Pose3d rotation =
          new Pose3d(new Translation3d(), new Rotation3d(0, 0, Math.toRadians(yawDegrees)));
      rotation =
          rotation.transformBy(
              new Transform3d(
                  new Translation3d(),
                  new Rotation3d(Math.toRadians(rollDegrees), Math.toRadians(pitchDegrees), 0)));
      return new Transform3d(xMeters, yMeters, zMeters, rotation.getRotation());
    }
  }

  /** REV PDH / CTRE PDP CAN ID and logging. */
  public static final class PowerConstants {
    /** CAN ID of the Power Distribution Hub (default REV PDH is 1). */
    public static final int PDH_CAN_ID = 1;
  }

  public static final class FieldCoordinates {
    // TODO change if game necessitates
    public static final Translation2d FIELD_CENTER = new Translation2d(8.270494, 4.034663);

    /** Where the physics sim starts the robot: open floor in the blue alliance zone. */
    public static final Pose2d SIM_START_POSE =
        new Pose2d(2.5, FIELD_CENTER.getY(), Rotation2d.kZero);
  }

  /**
   * Two-stage cascade elevator. Positions are carriage height in meters above the bottom hard stop.
   */
  public static final class ElevatorConstants {
    // ---- Hardware ----
    /** No current robot has an elevator; set true on the one that does. Sim always has one. */
    public static final boolean ENABLED_ON_REAL_ROBOT = false;

    // Wiring comes from the robot's config file.
    public static final int MOTOR_CAN_ID = RobotConfigLoader.getInt("mech.elevator_motor_can_id");
    public static final int BOTTOM_LIMIT_SWITCH_DIO =
        RobotConfigLoader.getInt("mech.elevator_bottom_limit_dio");

    /** Wired normally-open with the roboRIO pull-up, so the DIO reads false when pressed. */
    public static final boolean LIMIT_SWITCH_PRESSED_VALUE = false;

    // TUNED, NOT DERIVED (2026-11-07): placeholder until the build team measures the real elevator.
    public static final double STATOR_CURRENT_LIMIT_AMPS = 80.0;
    public static final double SUPPLY_CURRENT_LIMIT_AMPS = 40.0;

    // ---- Drivetrain of the mechanism ----
    // TUNED, NOT DERIVED (2026-11-07): placeholder until the build team measures the real elevator.
    public static final double GEAR_RATIO = 6.0; // motor rotations per drum rotation
    public static final double DRUM_PITCH_DIAMETER_METERS = 0.04463; // 22T #25 sprocket

    /** Cascade rigging: the carriage moves this many times as far as the first stage. */
    public static final double RIGGING_RATIO = 2.0;

    /** Motor rotor rotations per meter of carriage travel. */
    public static final double ROTOR_ROTATIONS_PER_METER =
        GEAR_RATIO / (Math.PI * DRUM_PITCH_DIAMETER_METERS * RIGGING_RATIO);

    public static final double CARRIAGE_MASS_KG = 5.0;
    public static final double STAGE_1_MASS_KG = 3.0;

    // ---- Travel and setpoints (carriage height, meters) ----
    // TUNED, NOT DERIVED (2026-11-07): placeholder until the build team measures the real elevator.
    public static final double MIN_HEIGHT_METERS = 0.0;
    public static final double MAX_HEIGHT_METERS = 1.20;
    public static final double STOW_HEIGHT_METERS = 0.0;
    public static final double LOW_HEIGHT_METERS = 0.40;
    public static final double MID_HEIGHT_METERS = 0.80;
    public static final double HIGH_HEIGHT_METERS = 1.15;
    public static final double POSITION_TOLERANCE_METERS = 0.01;

    // ---- Homing ----
    // TUNED, NOT DERIVED (2026-11-07). Negative is down.
    public static final double HOMING_VOLTS = -1.5;
    // 200 x 20 ms = 4 s, so a broken switch can't stall the motor against the hard stop.
    public static final int HOMING_TIMEOUT_LOOPS = 200;

    // ---- Alerts ----
    // 100 x 20 ms = 2 s. TUNED, NOT DERIVED (2026-11-07).
    public static final int NOT_ARRIVED_TIMEOUT_LOOPS = 100;

    // ---- Landing on the bottom hard stop ----
    // Motion Magic stops this far up, then a gentle push lands the carriage without slamming.
    // TUNED, NOT DERIVED (2026-11-07).
    public static final double LANDING_HEIGHT_METERS = 0.03;
    public static final double LANDING_VOLTS = -0.5;

    // ---- Closed loop (Phoenix Slot0, mechanism units = meters) ----
    // kG, kV, kA come from the motor model and masses; ElevatorPhysicsTest checks them.
    // kP, kD, kS and the profile below: TUNED, NOT DERIVED (2026-11-07), tune on the robot.
    public static final double KP = 60.0; // V per meter of error
    public static final double KI = 0.0;
    public static final double KD = 1.0; // V per m/s of error
    public static final double KS = 0.05; // V
    public static final double KG = 0.80; // V to hold against gravity
    public static final double KV = 2.55; // V per m/s
    public static final double KA = 0.07; // V per m/s^2

    public static final double CRUISE_VELOCITY_MPS = 2.5;
    public static final double ACCELERATION_MPS2 = 8.0;
    public static final double JERK_MPS3 = 80.0;

    // ---- Geometry (robot frame: +x forward, +y left, +z up, origin on the floor) ----
    // Also sizes the 3D model, rebuilt by the tests in src/test/java/frc/robot/view3d/.
    // TUNED, NOT DERIVED (2026-11-07): placeholder until the build team measures the real elevator.
    public static final double ELEVATOR_X_METERS = 0.10;
    public static final double BASE_BOTTOM_Z_METERS = 0.08;
    public static final double BASE_HEIGHT_METERS = 0.90;
    public static final double BASE_RAIL_SPACING_METERS = 0.50; // outer rail centers, along y
    public static final double STAGE_1_BOTTOM_Z_METERS = 0.10;
    public static final double STAGE_1_HEIGHT_METERS = 0.88;
    public static final double STAGE_1_RAIL_SPACING_METERS = 0.44;
    public static final double CARRIAGE_BOTTOM_Z_METERS = 0.12;
    public static final double CARRIAGE_HEIGHT_METERS = 0.25;
    public static final double CARRIAGE_WIDTH_METERS = 0.38;
    public static final double RAIL_TUBE_X_METERS = 0.0508; // 2x1 tube, 2in along x
    public static final double RAIL_TUBE_Y_METERS = 0.0254; // 1in along y
    public static final double CHASSIS_LENGTH_METERS = 0.70;
    public static final double CHASSIS_WIDTH_METERS = 0.70;
    public static final double CHASSIS_HEIGHT_METERS = 0.10;
    public static final double CHASSIS_BOTTOM_Z_METERS = 0.03;
  }
}
