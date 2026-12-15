package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.util.RobotConfigLoader;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * Alecto's config file loads, and the keys the robot reads at startup are there and make sense.
 *
 * <p>These check that values are sensible (above zero, and so on), not exact numbers, so that
 * rewiring a motor or retuning a gain in config_alecto.properties doesn't break the test.
 */
// "robot": guards code that runs on the real robot. ./gradlew robotTest runs only these.
@Tag("robot")
public class ConfigSystemTest {

  /** Pretend to be Alecto's roboRIO, so the loader picks the file it would pick on the robot. */
  @BeforeAll
  public static void pretendToBeAlecto() {
    RobotConfigLoader.setSerialNumberOverride(RobotConfigLoader.MISSISSIPPI_SERIAL);
    RobotConfigLoader.clearCache();
  }

  /** Alecto's serial number is the one the robot reports. */
  @Test
  public void alectoSerialIsUsed() {
    assertEquals(RobotConfigLoader.MISSISSIPPI_SERIAL, Constants.ROBOT_SERIAL_NUMBER);
  }

  /** The drive motor IDs, gains and module positions are there and make sense. */
  @Test
  public void driveWiringAndGainsLoad() {
    assertTrue(RobotConfigLoader.getDouble("tuner.steer_kp") > 0, "Steer kP should be positive");
    assertTrue(
        RobotConfigLoader.getDouble("tuner.drive_kp") >= 0, "Drive kP should not be negative");
    assertTrue(RobotConfigLoader.getInt("tuner.pigeon_id") > 0, "Pigeon ID should be positive");
    assertTrue(
        RobotConfigLoader.getInt("tuner.front_left_drive_motor_id") > 0,
        "Front left drive motor ID should be positive");
    assertTrue(
        RobotConfigLoader.getInt("tuner.front_left_steer_motor_id") > 0,
        "Front left steer motor ID should be positive");
    assertTrue(
        RobotConfigLoader.getInt("tuner.front_left_encoder_id") > 0,
        "Front left encoder ID should be positive");
    assertNotEquals(
        0.0,
        RobotConfigLoader.getDouble("tuner.front_left_pos.x_inches"),
        "Front left X position should not be zero");
    assertNotEquals(
        0.0,
        RobotConfigLoader.getDouble("tuner.front_left_pos.y_inches"),
        "Front left Y position should not be zero");
  }

  /** The drive's design numbers (current limits, speed, gear ratios, wheel size) are positive. */
  @Test
  public void driveDesignNumbersLoad() {
    assertTrue(
        RobotConfigLoader.getDouble("tuner.slip_current_amps") > 0,
        "Slip current should be positive");
    assertTrue(
        RobotConfigLoader.getDouble("tuner.stator_current_limit_amps") > 0,
        "Stator current limit should be positive");
    assertTrue(
        RobotConfigLoader.getDouble("tuner.speed_at_12_volts_meters_per_sec") > 0,
        "Speed at 12 volts should be positive");
    assertTrue(
        RobotConfigLoader.getDouble("tuner.drive_gear_ratio") > 0,
        "Drive gear ratio should be positive");
    assertTrue(
        RobotConfigLoader.getDouble("tuner.steer_gear_ratio") > 0,
        "Steer gear ratio should be positive");
    assertTrue(
        RobotConfigLoader.getDouble("tuner.wheel_radius_inches") > 0,
        "Wheel radius should be positive");
  }

  /** The vision filters are in range, and every camera has a name. */
  @Test
  public void visionSettingsLoad() {
    double maxAmbiguity = Constants.VisionConstants.MAX_AMBIGUITY;
    assertTrue(maxAmbiguity > 0 && maxAmbiguity < 1, "Max ambiguity should be between 0 and 1");
    assertTrue(Constants.VisionConstants.MAX_Z_ERROR > 0, "Max Z error should be positive");
    assertTrue(
        Constants.VisionConstants.LINEAR_STD_DEV_BASELINE > 0,
        "Linear std dev baseline should be positive");
    assertTrue(
        Constants.VisionConstants.ANGULAR_STD_DEV_BASELINE > 0,
        "Angular std dev baseline should be positive");

    int cameraCount = Constants.VisionConstants.NUMBER_OF_CAMERAS;
    assertTrue(cameraCount > 0, "Alecto should have at least one camera");
    assertEquals(cameraCount, Constants.VisionConstants.CAMERA_NAMES.length);
    for (String name : Constants.VisionConstants.CAMERA_NAMES) {
      assertFalse(name.isBlank(), "Every camera needs a name");
    }
  }
}
