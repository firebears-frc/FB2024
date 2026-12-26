package first.robot.subsystems.vision;

import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** Estimates the pose of the robot using the AprilTags seen by a single camera. */
public class Vision {
  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
  private final String logKey;
  private final Transform3d cameraOffset;
  private final VisionConsumer consumer;
  private final PhotonPoseEstimator poseEstimator;

  private double lastTimestamp = 0.0;

  /** Creates a new Vision. */
  public Vision(String name, VisionIO io, Transform3d cameraOffset, VisionConsumer consumer) {
    this.io = io;
    this.logKey = "Vision/" + name;
    this.cameraOffset = cameraOffset;
    this.consumer = consumer;
    poseEstimator = new PhotonPoseEstimator(VisionConstants.FIELD, cameraOffset);

    // Register periodic method with scheduler
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(logKey, inputs);

    if (!inputs.connected) {
      logRejected("No Connection");
      return;
    }

    // Only use each result once
    double timestamp = inputs.pipelineResult.getTimestampSeconds();
    if (timestamp == lastTimestamp) return;
    lastTimestamp = timestamp;

    Logger.recordOutput(logKey + "/TargetIDs", getIDs(inputs.pipelineResult.getTargets()));
    if (!inputs.pipelineResult.hasTargets()) {
      logRejected("No Targets");
      return;
    }

    // Prefer the multi-tag pose calculated by the coprocessor
    Optional<EstimatedRobotPose> estimate =
        poseEstimator
            .estimateCoprocMultiTagPose(inputs.pipelineResult)
            .or(() -> poseEstimator.estimateLowestAmbiguityPose(inputs.pipelineResult));
    if (estimate.isEmpty()) {
      logRejected("No Pose");
      return;
    }

    Pose3d pose = estimate.get().estimatedPose;
    if (!isPoseValid(pose)) {
      logRejected("Invalid Pose Location");
      return;
    }

    List<PhotonTrackedTarget> targets = estimate.get().targetsUsed;
    Optional<Matrix<N3, N1>> stdDevs = getStdDevs(targets, pose);
    if (stdDevs.isEmpty()) {
      logRejected("Invalid Standard Deviations");
      return;
    }

    Logger.recordOutput(logKey + "/HasPose", true);
    Logger.recordOutput(logKey + "/Pose", pose);
    Logger.recordOutput(logKey + "/Strategy", estimate.get().strategy.toString());
    Logger.recordOutput(logKey + "/StdDevs", stdDevs.get().getData());
    Logger.recordOutput(logKey + "/TargetIDsUsed", getIDs(targets));
    Logger.recordOutput(
        logKey + "/UsedTargetPoses",
        targets.stream()
            .map(target ->
                pose.transformBy(cameraOffset).transformBy(target.getBestCameraToTarget()))
            .toArray(Pose3d[]::new));

    consumer.accept(pose.toPose2d(), estimate.get().timestampSeconds, stdDevs.get());
  }

  /** Clears the logged pose, with the reason logged as the strategy. */
  private void logRejected(String reason) {
    Logger.recordOutput(logKey + "/HasPose", false);
    Logger.recordOutput(logKey + "/Pose", Pose3d.ZERO);
    Logger.recordOutput(logKey + "/Strategy", reason);
    Logger.recordOutput(logKey + "/StdDevs", new double[0]);
    Logger.recordOutput(logKey + "/TargetIDsUsed", new int[0]);
    Logger.recordOutput(logKey + "/UsedTargetPoses", new Pose3d[0]);
  }

  private static int[] getIDs(List<PhotonTrackedTarget> targets) {
    return targets.stream().mapToInt(PhotonTrackedTarget::getFiducialId).toArray();
  }

  /** Returns the standard deviations for a pose, or empty if it shouldn't be trusted. */
  private static Optional<Matrix<N3, N1>> getStdDevs(
      List<PhotonTrackedTarget> targets, Pose3d pose) {
    double[] distances =
        targets.stream()
            .flatMap(target -> VisionConstants.FIELD.getTagPose(target.getFiducialId()).stream())
            .mapToDouble(tag -> tag.getTranslation().getDistance(pose.getTranslation()))
            .toArray();
    if (distances.length == 0) return Optional.empty();

    double totalDistance = 0.0;
    for (double distance : distances) totalDistance += distance;
    double averageDistance = totalDistance / distances.length;

    boolean multiTag = distances.length > 1;
    if (!multiTag && averageDistance > VisionConstants.MAX_SINGLE_TAG_DISTANCE) {
      return Optional.empty();
    }

    // Trust the pose less as the tags get farther away
    Matrix<N3, N1> stdDevs =
        multiTag ? VisionConstants.MULTI_TAG_STD_DEVS : VisionConstants.SINGLE_TAG_STD_DEVS;
    return Optional.of(stdDevs.times(1.0 + (averageDistance * averageDistance / 30.0)));
  }

  /** Returns whether a pose is on the field, near the ground, and close to level. */
  private static boolean isPoseValid(Pose3d pose) {
    double maxX = VisionConstants.FIELD.getFieldLength() / 2.0 + VisionConstants.FIELD_MARGIN;
    double maxY = VisionConstants.FIELD.getFieldWidth() / 2.0 + VisionConstants.FIELD_MARGIN;
    return Math.abs(pose.getX()) <= maxX
        && Math.abs(pose.getY()) <= maxY
        && Math.abs(pose.getZ()) <= VisionConstants.MAX_HEIGHT
        && Math.abs(pose.getRotation().getX()) <= VisionConstants.MAX_TILT
        && Math.abs(pose.getRotation().getY()) <= VisionConstants.MAX_TILT;
  }
}
