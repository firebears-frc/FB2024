package first.robot.subsystems.vision;

import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public class VisionIOSim extends VisionIOPhotonVision {
  private final Supplier<Pose2d> poseSupplier;
  private final VisionSystemSim visionSim;

  /**
   * Creates a new VisionIOSim.
   *
   * @param poseSupplier The true pose of the robot, which must not include vision measurements.
   */
  public VisionIOSim(String cameraName, Transform3d cameraOffset, Supplier<Pose2d> poseSupplier) {
    super(cameraName);
    this.poseSupplier = poseSupplier;

    visionSim = new VisionSystemSim(cameraName);
    visionSim.addAprilTags(VisionConstants.FIELD);
    visionSim.addCamera(
        new PhotonCameraSim(camera, arducamOV2311(), VisionConstants.FIELD), cameraOffset);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    visionSim.update(poseSupplier.get());
    super.updateInputs(inputs);
    // The simulated camera doesn't publish a heartbeat until its first frame
    inputs.connected = true;
  }

  private static SimCameraProperties arducamOV2311() {
    return new SimCameraProperties()
        .setCalibration(1280, 800, Rotation2d.fromDegrees(75.0))
        .setCalibError(0.35, 0.10)
        .setFPS(60)
        .setAvgLatencyMs(10)
        .setLatencyStdDevMs(5);
  }
}
