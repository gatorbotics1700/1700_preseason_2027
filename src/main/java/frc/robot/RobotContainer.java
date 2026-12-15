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

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.TunerConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.commands.drive.DriveCommands;
import frc.robot.commands.drive.DriveSystemsCheckCommands;
import frc.robot.commands.mech.ElevatorCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.mech.ElevatorIO;
import frc.robot.subsystems.mech.ElevatorIOSimPhysics;
import frc.robot.subsystems.mech.ElevatorIOTalonFX;
import frc.robot.subsystems.mech.ElevatorSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.CommandSimMacXboxController;
import frc.robot.util.RobotConfigLoader;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Vision vision;
  private final ElevatorSubsystem elevatorSubsystem;

  // Built once: the scheduler runs a subsystem's periodic() every loop on its own.

  // Controllers
  private CommandXboxController controller = null; // port 0
  private CommandXboxController controller_two = null; // port 1
  // Simulator only: Keyboard 2 in the Sim GUI drives the elevator.
  private static final int SIM_ELEVATOR_KEYBOARD_PORT = 2;
  // The sim carriage boots a little up, so it starts un-homed like a real robot would.
  private static final double SIM_ELEVATOR_START_HEIGHT_METERS = 0.05;
  // An arrow key moves its keyboard axis all the way to -1 or 1; past half counts as pressed.
  private static final double ARROW_KEY_PRESSED = 0.5;

  // Dashboard inputs
  // private final MultiStepAutoChooser multiStepAutoChooser; // COMMENTED OUT - using PathPlanner
  // pre-made autos
  private final LoggedDashboardChooser<Command> autoChooser;
  private Supplier<Pose2d> robotPose;
  private Supplier<ChassisSpeeds> chassisSpeeds;

  /** Null when {@link Constants.Mode#REPLAY} (no hardware). */

  // Real robot, simulator or replay. Always Constants.currentMode on the robot; a test can pick
  // REAL to build the real-hardware wiring on a laptop (RobotStartsTest).
  private final Constants.Mode mode;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    this(Constants.currentMode);
  }

  /** Builds the robot for one mode. Robot.java uses the constructor above; tests use this one. */
  public RobotContainer(Constants.Mode mode) {
    this.mode = mode;

    // Set up robot depending on mode
    switch (mode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight),
                (pose) -> {});
        vision = new Vision(drive, createRealCameras());
        elevatorSubsystem =
            new ElevatorSubsystem(
                ElevatorConstants.ENABLED_ON_REAL_ROBOT
                    ? new ElevatorIOTalonFX()
                    : new ElevatorIO() {});
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight),
                (pose) -> {});
        vision = new Vision(drive, createSimCameras(drive));
        drive.setPose(Constants.FieldCoordinates.SIM_START_POSE);
        elevatorSubsystem =
            new ElevatorSubsystem(new ElevatorIOSimPhysics(SIM_ELEVATOR_START_HEIGHT_METERS));
        DriverStation.silenceJoystickConnectionWarning(true);
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                (pose) -> {});
        vision = new Vision(drive);
        elevatorSubsystem = new ElevatorSubsystem(new ElevatorIO() {});

        break;
    }

    robotPose =
        () -> {
          return drive.getPose();
        };
    chassisSpeeds =
        () -> {
          return drive.getChassisSpeeds();
        };

    // Set up auto routines with PathPlanner's auto chooser (using pre-made .auto files)
    autoChooser =
        new LoggedDashboardChooser<>("Auto/PathPlanner Auto", AutoBuilder.buildAutoChooser());
    autoChooser.addOption("Elevator Demo", ElevatorCommands.demoCycle(elevatorSubsystem));

    // COMMENTED OUT - using PathPlanner pre-made autos instead of DynamicAutoBuilder
    // multiStepAutoChooser =
    //     new MultiStepAutoChooser(
    //         intakeSubsystem,
    //         drive,
    //         climberSubsystem,
    //         hoodSubsystem,
    //         shooterSubsystem,
    //         turretSubsystem,
    //         hopperFloorSubsystem,
    //         robotPose,
    //         chassisSpeeds);

    // Set up SysId routines
    // autoChooser.addOption(
    // "Drive Wheel Radius Characterization",
    // DriveCommands.wheelRadiusCharacterization(drive));
    // autoChooser.addOption(
    // "Drive Simple FF Characterization",
    // DriveCommands.feedforwardCharacterization(drive));
  }

  /** Builds one real PhotonVision camera for each camera listed in the config file. */
  private VisionIO[] createRealCameras() {
    VisionIO[] cameras = new VisionIO[VisionConstants.NUMBER_OF_CAMERAS];
    for (int i = 0; i < cameras.length; i++) {
      cameras[i] =
          new VisionIOPhotonVision(
              VisionConstants.CAMERA_NAMES[i], VisionConstants.ROBOT_TO_CAMERA_TRANSFORMS_ARRAY[i]);
    }
    return cameras;
  }

  /** Builds one simulated camera for each camera listed in the config file. */
  private VisionIO[] createSimCameras(Drive drive) {
    VisionIO[] cameras = new VisionIO[VisionConstants.NUMBER_OF_CAMERAS];
    for (int i = 0; i < cameras.length; i++) {
      // The sim camera needs the robot's pose to work out which tags it can see.
      cameras[i] =
          new VisionIOPhotonVisionSim(
              VisionConstants.CAMERA_NAMES[i],
              VisionConstants.ROBOT_TO_CAMERA_TRANSFORMS_ARRAY[i],
              drive::getPose);
    }
    return cameras;
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  public void configureDriverButtonBindings() {
    if (DriverStation.isJoystickConnected(0)) {
      if (mode == Constants.Mode.SIM && System.getProperty("os.name").contains("Mac")) {
        controller = new CommandSimMacXboxController(0);
      } else {
        controller = new CommandXboxController(0);
      }

      // Default command, normal field-relative drive
      Trigger driverControl =
          new Trigger(
              () ->
                  Math.abs(controller.getLeftY()) > 0.1
                      || Math.abs(controller.getLeftX()) > 0.1
                      || Math.abs(controller.getRightX()) > 0.1);

      if (DriverStation.getAlliance().get() == DriverStation.Alliance.Red) {
        driverControl
            .whileTrue(
                DriveCommands.joystickDrive(
                    drive,
                    () -> modifyJoystickAxis(controller.getLeftY()), // Changed to raw values
                    () -> modifyJoystickAxis(controller.getLeftX()), // Changed to raw values
                    () -> modifyJoystickAxis(-controller.getRightX()))) // Changed to raw values
            .onFalse(DriveCommands.stopDriveCommand(drive));
      } else {
        driverControl
            .whileTrue(
                DriveCommands.joystickDrive(
                    drive,
                    () -> modifyJoystickAxis(-controller.getLeftY()), // Changed to raw values
                    () -> modifyJoystickAxis(-controller.getLeftX()), // Changed to raw values
                    () -> modifyJoystickAxis(-controller.getRightX()))) // Changed to raw values
            .onFalse(DriveCommands.stopDriveCommand(drive));
      }
    }
  }

  public void configureCodriverButtonBindings() {
    if (DriverStation.isJoystickConnected(1)) {
      if (mode == Constants.Mode.SIM && System.getProperty("os.name").contains("Mac")) {
        controller_two = new CommandSimMacXboxController(1);
      } else {
        controller_two = new CommandXboxController(1);
      }

      if (mode == Constants.Mode.REAL) {}
    }
  }

  public void configureCompDriverButtonBindings() {
    if (DriverStation.isJoystickConnected(0)) {
      if (mode == Constants.Mode.SIM && System.getProperty("os.name").contains("Mac")) {
        controller = new CommandSimMacXboxController(0);
      } else {
        controller = new CommandXboxController(0);
      }

      // Default command, normal field-relative drive
      Trigger driverControl =
          new Trigger(
              () ->
                  Math.abs(controller.getLeftY()) > 0.1
                      || Math.abs(controller.getLeftX()) > 0.1
                      || Math.abs(controller.getRightX()) > 0.1);

      if (DriverStation.getAlliance().get() == DriverStation.Alliance.Red) {
        driverControl
            .whileTrue(
                DriveCommands.joystickDrive(
                    drive,
                    () -> modifyJoystickAxis(controller.getLeftY()), // Changed to raw values
                    () -> modifyJoystickAxis(controller.getLeftX()), // Changed to raw values
                    () -> modifyJoystickAxis(-controller.getRightX()))) // Changed to raw values
            .onFalse(DriveCommands.stopDriveCommand(drive));
      } else {
        driverControl
            .whileTrue(
                DriveCommands.joystickDrive(
                    drive,
                    () -> modifyJoystickAxis(-controller.getLeftY()), // Changed to raw values
                    () -> modifyJoystickAxis(-controller.getLeftX()), // Changed to raw values
                    () -> modifyJoystickAxis(-controller.getRightX()))) // Changed to raw values
            .onFalse(DriveCommands.stopDriveCommand(drive));
      }
    }
  }

  public void configureCompCodriverButtonBindings() {
    // TODO actually call this method
    if (DriverStation.isJoystickConnected(1)) {
      if (mode == Constants.Mode.SIM && System.getProperty("os.name").contains("Mac")) {
        controller_two = new CommandSimMacXboxController(1);
        // putting this here because it should only run when we're in sim!

      } else {
        controller_two = new CommandXboxController(1);
      }
    }
  }

  public void configureSysIdButtons() {
    CommandScheduler.getInstance().getActiveButtonLoop().clear();
    if (DriverStation.isJoystickConnected(1)) {
      if (mode == Constants.Mode.SIM && System.getProperty("os.name").contains("Mac")) {
        controller_two = new CommandSimMacXboxController(1);
        // putting this here because it should only run when we're in sim!

      } else {
        controller_two = new CommandXboxController(1);
      }

      // TODO: drivetrain sysid buttons -- uncomment for use
      controller_two.a().whileTrue(drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
      controller_two.b().whileTrue(drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
      controller_two.x().whileTrue(drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
      controller_two.y().whileTrue(drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    }
  }

  /** Elevator controls: codriver D-pad picks a height and Back homes; arrow keys in the sim. */
  public void configureElevatorBindings() {
    if (mode == Constants.Mode.SIM) {
      configureElevatorSimKeys();
    }
    if (controller_two == null) {
      return;
    }
    controller_two.back().onTrue(ElevatorCommands.home(elevatorSubsystem));
    controller_two
        .povDown()
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.STOW_HEIGHT_METERS));
    controller_two
        .povLeft()
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.LOW_HEIGHT_METERS));
    controller_two
        .povRight()
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.MID_HEIGHT_METERS));
    controller_two
        .povUp()
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.HIGH_HEIGHT_METERS));
  }

  /**
   * Simulator only: arrow keys pick a height like the D-pad, and Home (Fn+Left on a Mac) homes.
   * simgui-ds.json puts Keyboard 2 on joystick 2: arrows are axes 0 and 1, Home is button 2.
   */
  private void configureElevatorSimKeys() {
    CommandGenericHID keyboard = new CommandGenericHID(SIM_ELEVATOR_KEYBOARD_PORT);
    keyboard.button(2).onTrue(ElevatorCommands.home(elevatorSubsystem));
    keyboard
        .axisGreaterThan(1, ARROW_KEY_PRESSED)
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.STOW_HEIGHT_METERS));
    keyboard
        .axisLessThan(0, -ARROW_KEY_PRESSED)
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.LOW_HEIGHT_METERS));
    keyboard
        .axisGreaterThan(0, ARROW_KEY_PRESSED)
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.MID_HEIGHT_METERS));
    keyboard
        .axisLessThan(1, -ARROW_KEY_PRESSED)
        .onTrue(ElevatorCommands.goTo(elevatorSubsystem, ElevatorConstants.HIGH_HEIGHT_METERS));
  }

  public Command getAutonomousCommand() {
    // Using PathPlanner pre-made autos
    Command selected = autoChooser.get();
    return selected != null ? selected : Commands.none();

    // COMMENTED OUT - using PathPlanner pre-made autos instead of DynamicAutoBuilder
    // try {
    //   return multiStepAutoChooser.getAutonomousCommand();
    // } catch (Exception ioe) {
    //   System.out.println("bad io error");
    // return Commands.none();
    // }
  }

  public Optional<Pose2d> getAutoStartPose() {
    // TODO: Implement start pose extraction from PathPlanner auto if needed
    return Optional.empty();

    // COMMENTED OUT - using PathPlanner pre-made autos instead of DynamicAutoBuilder
    // return multiStepAutoChooser.getAutoStartPose();
  }

  public Drive getDriveSubsystem() {
    return drive;
  }

  private double deadband(double value, double deadband) {
    // If controller reads very tiny value close to zero, we don't want to make the
    // robot think it has to move
    // Without deadband, robot will think it has to move, and then it will go crazy
    if (Math.abs(value) > deadband) {
      if (value > 0.0) {
        return (value - deadband) / (1.0 - deadband);
      } else {
        return (value + deadband) / (1.0 - deadband);
      }
    } else {
      return 0.0; // Return 0 if absolute value is within desired margin of error
    }
  }

  private double modifyJoystickAxis(double value) {
    // Deadband
    value = deadband(value, 0.025);

    // Square the axis
    value =
        Math.copySign(
            RobotConfigLoader.getDouble("container.joystick_scale_factor") * Math.pow(value, 2),
            value);

    if (drive.getSlowDrive()) {
      return 0.5 * value;
    }

    return value;
  }

  public void configureButtonBindings() {
    CommandScheduler.getInstance().getActiveButtonLoop().clear();
    configureCompDriverButtonBindings();
    configureCompCodriverButtonBindings();
    configureElevatorBindings();
    // configureDriverButtonBindings();
    // configureCodriverButtonBindings();
  }

  public void configureSystemCheckButtons() {
    CommandScheduler.getInstance().getActiveButtonLoop().clear();
    if (DriverStation.isJoystickConnected(1)) {
      if (mode == Constants.Mode.SIM && System.getProperty("os.name").contains("Mac")) {
        controller_two = new CommandSimMacXboxController(1);
        // putting this here because it should only run when we're in sim!

      } else {
        controller_two = new CommandXboxController(1);
      }
      controller_two
          .rightTrigger()
          .onTrue(
              new InstantCommand(
                  () ->
                      CommandScheduler.getInstance()
                          .schedule(DriveSystemsCheckCommands.DriveSystemCheckCommand(drive))));
    }
  }

  public void teleopInit() {
    configureButtonBindings();
  }

  public void periodic() {
    robotContainerLogs();

    // multiStepAutoChooser.updateChooserOptions();

    // Print path name to console me thinks
    // String selectedPathName = multiStepAutoChooser.getSelectedPathName();
    // System.out.flush(); // Ensure output appears immediately
  }

  public void robotContainerLogs() {
    // Log command scheduler status
    Logger.recordOutput("Commands/SchedulerActive", true);
    Logger.recordOutput("Commands/LogTime", System.currentTimeMillis());

    // Log command information with names
    Command driveCmd = drive.getCurrentCommand();

    Logger.recordOutput("Commands/DriveCommand", driveCmd != null ? driveCmd.getName() : "None");

    // Log if commands are running
    Logger.recordOutput("Commands/DriveCommandActive", driveCmd != null);
  }
}
