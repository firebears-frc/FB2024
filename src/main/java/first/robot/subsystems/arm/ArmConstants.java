package first.robot.subsystems.arm;

import org.wpilib.math.geometry.Rotation2d;

public class ArmConstants {
  public static final double GEAR_RATIO = 192.0;

  public static final Rotation2d MINIMUM = Rotation2d.fromDegrees(-5.0);
  public static final Rotation2d MAXIMUM = Rotation2d.fromDegrees(100.0);
}
