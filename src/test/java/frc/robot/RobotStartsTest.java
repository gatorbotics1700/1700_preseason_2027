package frc.robot;

import static org.junit.jupiter.api.Assertions.assertNotNull;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.util.RobotConfigLoader;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * Smoke test: the whole robot builds with the REAL-robot wiring (TalonFX motors, Pigeon2 gyro,
 * PhotonVision cameras, CAN IDs from config_alecto.properties) and runs a few loops without
 * crashing. On a laptop the motors are pretend ones, so this catches startup crashes and missing
 * config keys, not wiring mistakes such as a wrong CAN ID.
 *
 * <p>The robot is built once for the whole class, like on the real robot: the drive sets up
 * PathPlanner and its odometry thread once per program, so building it twice would fail.
 */
// "robot": guards code that runs on the real robot. ./gradlew robotTest runs only these.
@Tag("robot")
public class RobotStartsTest {

  // 50 loops of 20 ms = 1 s of robot time.
  private static final int ONE_SECOND_OF_LOOPS = 50;

  private static RobotContainer robot;

  /** Starts WPILib, pretends to be Alecto's roboRIO, and builds the real-robot wiring. */
  @BeforeAll
  public static void buildRealRobot() {
    HAL.initialize(500, 0);
    RobotConfigLoader.setSerialNumberOverride(RobotConfigLoader.MISSISSIPPI_SERIAL);
    RobotConfigLoader.clearCache();
    robot = new RobotContainer(Constants.Mode.REAL);
  }

  /** The drive and the auto chooser were built. */
  @Test
  public void realRobotBuilds() {
    assertNotNull(robot.getDriveSubsystem());
    assertNotNull(robot.getAutonomousCommand());
  }

  /** One second of disabled loops runs without crashing. */
  @Test
  public void runsWhileDisabled() {
    setEnabled(false);
    runLoops(ONE_SECOND_OF_LOOPS);
  }

  /** Teleop starts (button bindings) and one second of enabled loops runs without crashing. */
  @Test
  public void runsInTeleop() {
    setEnabled(true);
    robot.teleopInit();
    runLoops(ONE_SECOND_OF_LOOPS);
    setEnabled(false);
  }

  /** Runs the robot's loop the way Robot.java does: the scheduler, then the container. */
  private static void runLoops(int loops) {
    for (int i = 0; i < loops; i++) {
      CommandScheduler.getInstance().run();
      robot.periodic();
    }
  }

  /** Turns the pretend robot on or off. */
  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }
}
