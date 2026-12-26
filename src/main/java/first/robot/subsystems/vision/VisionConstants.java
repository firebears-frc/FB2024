package first.robot.subsystems.vision;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;

public class VisionConstants {
  // The origin is at the center of the field, with +X toward the blue alliance wall
  public static final Field FIELD = Fields.FRC_2024_CRESCENDO.loadField();

  // Robot to camera transforms. The cameras are mounted upside down and tilted up.
  public static final Transform3d FRONT_CAMERA_OFFSET = cameraOffset(-11.5, 0.0, 13.0, 180.0);
  public static final Transform3d REAR_LEFT_CAMERA_OFFSET = cameraOffset(6.0, 10.0, 13.0, -60.0);
  public static final Transform3d REAR_RIGHT_CAMERA_OFFSET = cameraOffset(6.0, -10.0, 13.0, 60.0);

  // Standard deviations at close range, in meters and radians
  public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(1.50, 1.50, 2 * Math.PI);
  public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.30, 0.30, Math.PI);

  // Pose filtering
  public static final double MAX_SINGLE_TAG_DISTANCE = 4.0; // Meters
  public static final double MAX_HEIGHT = 0.5; // Meters
  public static final double FIELD_MARGIN = 0.5; // Meters
  public static final double MAX_TILT = UnitConversions.degreesToRadians(30.0);

  private static Transform3d cameraOffset(
      double xInches, double yInches, double zInches, double yawDegrees) {
    return new Transform3d(
        new Translation3d(
            UnitConversions.inchesToMeters(xInches),
            UnitConversions.inchesToMeters(yInches),
            UnitConversions.inchesToMeters(zInches)),
        new Rotation3d(
            UnitConversions.degreesToRadians(180.0),
            UnitConversions.degreesToRadians(-30.0),
            UnitConversions.degreesToRadians(yawDegrees)));
  }
}
