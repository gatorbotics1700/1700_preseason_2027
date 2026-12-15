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

package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.util.Calculations;
import java.util.ArrayList;
import java.util.LinkedList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Vision extends SubsystemBase {
  private final VisionConsumer consumer;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;
  private final List<Pose3d> tagPoses = new LinkedList<>();
  private ArrayList<Translation2d> simulatedTargets = new ArrayList<Translation2d>();

  public Vision(VisionConsumer consumer, VisionIO... io) {
    this.consumer = consumer;
    this.io = io;

    // Initialize inputs
    this.inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < inputs.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    // Initialize disconnected alerts
    this.disconnectedAlerts = new Alert[io.length];
    for (int i = 0; i < inputs.length; i++) {
      disconnectedAlerts[i] =
          new Alert(
              "Vision camera " + Integer.toString(i) + " is disconnected.", AlertType.kWarning);
    }
  }

  /**
   * Finds where on the floor the biggest detected object of one type (classID) is, or null.
   *
   * <p>WARNING: DO NOT CALL THIS METHOD until the TODOs below are fixed. Nothing calls it today,
   * and calling it as it is would break AprilTag tracking and crash in replay mode.
   *
   * <p>TODO (2026-12-14), CHECK WITH TEAM: fix these before anything calls this method.
   *
   * <ol>
   *   <li>It steals camera frames. getAllUnreadResults() empties the camera's list of new frames,
   *       and VisionIOPhotonVision.updateInputs() reads that same list every loop for AprilTags.
   *       Whichever reads second gets nothing, so the robot loses position updates and this method
   *       flickers between an object and null.
   *   <li>It crashes in replay mode. The loop counts to VisionConstants.NUMBER_OF_CAMERAS, but in
   *       replay Vision has no cameras, so io[0] does not exist.
   *   <li>The do-nothing VisionIO.getCamera() makes a new PhotonCamera on every call (50 a second
   *       if called every loop).
   *   <li>It only checks each frame's best target, so a frame where the wanted object is not the
   *       best target is skipped. Loop over result.getTargets() instead.
   *   <li>It divides by deltaZ, which is 0 when the camera looks level and positive when it looks
   *       up. Skip a target unless deltaZ is below 0 (the line from the camera points down).
   *   <li>It uses the robot's pose now, not when the frame was taken, so the answer is a little off
   *       while the robot moves. Fine for a first version.
   * </ol>
   *
   * <p>How to fix 1-3: move object detection into the IO layer, the way AprilTags already work. Add
   * an ObjectObservation record (timestamp, class ID, yaw, pitch, area) and an objectObservations
   * array to VisionIOInputs. Fill it in VisionIOPhotonVision.updateInputs() in the loop that
   * already reads each frame. Then read inputs[i].objectObservations here, loop to io.length, and
   * delete getCamera() from VisionIO. The object detections then show up in the log, so replay
   * works too.
   */
  public Pose2d getDetectedObjectPose(Pose2d robotPose, int classID) {
    Pose3d robotPose3d = new Pose3d(robotPose);
    Pose2d fuelPose = null;
    double maxArea =
        0; // keep track of the area because the greater the area that the target takes up, the
    // better the target
    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      // TODO (2026-12-14): read inputs, not the camera; this steals frames (problems 1 and 3).
      List<PhotonPipelineResult> allResults = io[cameraIndex].getCamera().getAllUnreadResults();
      for (PhotonPipelineResult result : allResults) {
        // TODO (2026-12-14): check every target, not only the best one (problem 4 above).
        PhotonTrackedTarget target = result.getBestTarget();
        Transform3d robotToCamera = VisionConstants.ROBOT_TO_CAMERA_TRANSFORMS_ARRAY[cameraIndex];
        // if the target is fuel
        if (target != null && target.getDetectedObjectClassID() == classID) {

          if (target.getArea()
              > maxArea) { // only calculate fuel pose if the new target is better than our current
            // best target
            maxArea = target.getArea();
            Pose3d cameraInFieldSpace = robotPose3d.transformBy(robotToCamera);
            // due to camera distortion we multiply by a constant that we find by graphing the
            // difference between the angle that photonvision calculates and the actual verified
            // angle in real life
            double targetPitchDegrees =
                -target.getPitch() * VisionConstants.OBJECT_DETECTION_TARGET_ANGLE_SCALAR;
            double targetYawDegrees =
                -target.getYaw() * VisionConstants.OBJECT_DETECTION_TARGET_ANGLE_SCALAR;
            // values for yaw and pitch
            Logger.recordOutput("DriveToFuel/Altered Target Pitch", targetPitchDegrees);
            Logger.recordOutput("DriveToFuel/Altered Target Yaw", targetYawDegrees);
            cameraInFieldSpace =
                cameraInFieldSpace.transformBy(
                    new Transform3d(
                        new Translation3d(),
                        new Rotation3d(
                            0,
                            Math.toRadians(targetPitchDegrees),
                            Math.toRadians(targetYawDegrees))));
            // create a 3d point translated an arbitrary distance out from the camera from where the
            // fuel is
            Translation3d towardObjectInRobotSpace =
                cameraInFieldSpace
                    .transformBy(
                        new Transform3d(
                            new Translation3d(
                                Centimeters.of(100), Centimeters.of(0), Centimeters.of(0)),
                            new Rotation3d()))
                    .getTranslation();
            // use two known points(cameraInFieldSpace,towardFuelInRobotSpace) to create a 3d linear
            // equation
            double deltaX = towardObjectInRobotSpace.getX() - cameraInFieldSpace.getX();
            double deltaY = towardObjectInRobotSpace.getY() - cameraInFieldSpace.getY();
            double deltaZ = towardObjectInRobotSpace.getZ() - cameraInFieldSpace.getZ();
            // TODO (2026-12-14): skip this target unless deltaZ < 0, or the division below is by
            // zero or lands behind the camera (problem 5 above).
            final Distance fuelRadius = Centimeters.of(7.5);
            // we know the fuel is on the ground. use the equation to solve for fuelpose
            Distance fuelPoseX =
                (fuelRadius.minus(cameraInFieldSpace.getMeasureZ()))
                    .div(deltaZ)
                    .times(deltaX)
                    .plus(cameraInFieldSpace.getMeasureX());
            Distance fuelPoseY =
                (fuelRadius.minus(cameraInFieldSpace.getMeasureZ()))
                    .div(deltaZ)
                    .times(deltaY)
                    .plus(cameraInFieldSpace.getMeasureY());
            fuelPose = new Pose2d(fuelPoseX, fuelPoseY, new Rotation2d());
          }
        }
      }
    }

    if (fuelPose == null) {
      return null;
    }
    double deltaX = fuelPose.getX() - robotPose3d.getX();
    double deltaY = fuelPose.getY() - robotPose3d.getY();
    // desired rotation is arbitrary because the fuel has no inherent rotation, currently faces the
    // robot towards the fuel
    fuelPose =
        new Pose2d(
            fuelPose.getMeasureX(),
            fuelPose.getMeasureY(),
            Calculations.angleToPoint(deltaX, deltaY));
    return fuelPose;
  }

  @Override
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs("Vision/Camera" + Integer.toString(i), inputs[i]);
    }

    // Initialize logging values
    List<Pose3d> allTagPoses = new LinkedList<>();
    List<Pose3d> allRobotPoses = new LinkedList<>();
    List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
    List<Pose3d> allRobotPosesRejected = new LinkedList<>();

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      // Update disconnected alert
      disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

      // Initialize logging values
      this.tagPoses.clear();
      List<Pose3d> robotPoses = new LinkedList<>();
      List<Pose3d> robotPosesAccepted = new LinkedList<>();
      List<Pose3d> robotPosesRejected = new LinkedList<>();

      // Add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = VisionConstants.APRIL_TAG_LAYOUT.getTagPose(tagId);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {
        // Check whether to reject pose
        boolean rejectPose =
            observation.tagCount() == 0 // Must have at least one tag
                || (observation.tagCount() == 1
                    && observation.ambiguity()
                        > VisionConstants.MAX_AMBIGUITY) // Cannot be high ambiguity
                || Math.abs(observation.pose().getZ())
                    > VisionConstants.MAX_Z_ERROR // Must have realistic Z coordinate

                // Must be within the field boundaries
                || observation.pose().getX() < 0.0
                || observation.pose().getX() > VisionConstants.APRIL_TAG_LAYOUT.getFieldLength()
                || observation.pose().getY() < 0.0
                || observation.pose().getY() > VisionConstants.APRIL_TAG_LAYOUT.getFieldWidth();

        // Add pose to log
        robotPoses.add(observation.pose());
        if (rejectPose) {
          robotPosesRejected.add(observation.pose());
        } else {
          robotPosesAccepted.add(observation.pose());
        }

        // Skip if rejected
        if (rejectPose) {
          continue;
        }

        // Calculate standard deviations
        double stdDevFactor =
            Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
        double linearStdDev = VisionConstants.LINEAR_STD_DEV_BASELINE * stdDevFactor;
        double angularStdDev = VisionConstants.ANGULAR_STD_DEV_BASELINE * stdDevFactor;
        // Apply multitag factors for MEGATAG_2 (Limelight) or PHOTONVISION with multiple tags
        if (observation.type() == PoseObservationType.MEGATAG_2
            || (observation.type() == PoseObservationType.PHOTONVISION
                && observation.tagCount() > 1)) {
          linearStdDev *= VisionConstants.LINEAR_STD_DEV_MULTITAG_FACTOR;
          angularStdDev *= VisionConstants.ANGULAR_STD_DEV_MULTITAG_FACTOR;
        }
        if (cameraIndex < VisionConstants.CAMERA_STD_DEV_FACTORS.length) {
          linearStdDev *= VisionConstants.CAMERA_STD_DEV_FACTORS[cameraIndex];
          angularStdDev *= VisionConstants.CAMERA_STD_DEV_FACTORS[cameraIndex];
        }

        // Send vision observation
        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }

      // Log camera datadata
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/TagPoses",
          tagPoses.toArray(new Pose3d[tagPoses.size()]));
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPoses",
          robotPoses.toArray(new Pose3d[robotPoses.size()]));
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesAccepted",
          robotPosesAccepted.toArray(new Pose3d[robotPosesAccepted.size()]));
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesRejected",
          robotPosesRejected.toArray(new Pose3d[robotPosesRejected.size()]));

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data
    Logger.recordOutput(
        "Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[allTagPoses.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesAccepted",
        allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesRejected",
        allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));

    for (int t = 0; t < simulatedTargets.size(); t++) {
      Translation2d target = simulatedTargets.get(t);
      Pose2d targetPose = new Pose2d(target, new Rotation2d());
      Logger.recordOutput("DriveToFuel/Simulated Target" + t, targetPose);
    }
  }

  @FunctionalInterface
  public interface VisionConsumer {
    void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
