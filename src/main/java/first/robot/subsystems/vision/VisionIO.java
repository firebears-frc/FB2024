package first.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;
import org.photonvision.targeting.PhotonPipelineResult;

@GenerateBlank
public interface VisionIO {
  @AutoLog
  public static class VisionIOInputs {
    public boolean connected = false;

    /** The newest result, which is kept until another one arrives. */
    public PhotonPipelineResult pipelineResult = new PhotonPipelineResult();
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(VisionIOInputs inputs) {}
}
