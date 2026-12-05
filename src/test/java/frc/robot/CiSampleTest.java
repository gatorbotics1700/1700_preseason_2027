package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;

/**
 * SAMPLE ONLY. DO NOT MERGE. These tests exist to show what the checks dashboard looks like with
 * passing, failing and skipped tests.
 */
public class CiSampleTest {
  private static final double DEGREES_PER_ROTATION = 360.0;

  @Test
  void halfRotationIs180Degrees() {
    assertEquals(180.0, 0.5 * DEGREES_PER_ROTATION, 0.001);
  }

  @Test
  void rollerSpeedIsPositive() {
    double rollerSpeed = 0.5;
    assertTrue(rollerSpeed > 0, "the roller should spin forward");
  }

  @Test
  void failsOnPurposeWrongNumber() {
    // Fails on purpose: a quarter rotation is 90 degrees, not 45.
    assertEquals(45.0, 0.25 * DEGREES_PER_ROTATION, 0.001, "quarter rotation in degrees");
  }

  @Test
  void failsOnPurposeWithACrash() {
    // Fails on purpose: using something that was never created.
    String motorName = null;
    assertEquals(5, motorName.length());
  }

  @Disabled("sample of a skipped test")
  @Test
  void skippedOnPurpose() {}
}
