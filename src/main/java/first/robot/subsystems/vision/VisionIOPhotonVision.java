package first.robot.subsystems.vision;

import org.photonvision.PhotonCamera;

public class VisionIOPhotonVision implements VisionIO {
  protected final PhotonCamera camera;

  /** Creates a new VisionIOPhotonVision. The name must match the camera name in PhotonVision. */
  public VisionIOPhotonVision(String cameraName) {
    camera = new PhotonCamera(cameraName);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = camera.isConnected();

    // Always read the results, since this also updates PhotonLib's disconnected alert
    var results = camera.getAllUnreadResults();
    if (!results.isEmpty()) inputs.pipelineResult = results.get(results.size() - 1);
  }
}
