package first.robot.commands;

import first.robot.subsystems.drive.Drive;
import first.robot.util.AllianceUtil;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** Commands to pathfind to set field positions. Poses are for blue and are mirrored for red. */
public class PathfindCommands {
  // The origin is at the center of the field, with +X toward the blue alliance wall
  private static final Pose2d SUBWOOFER_CENTER =
      new Pose2d(6.8205, -1.4445, Rotation2d.fromDegrees(180.0));
  private static final Pose2d SUBWOOFER_LEFT =
      new Pose2d(7.4705, -2.5445, Rotation2d.fromDegrees(-120.0));
  private static final Pose2d SUBWOOFER_RIGHT =
      new Pose2d(7.4705, -0.3445, Rotation2d.fromDegrees(120.0));
  private static final Pose2d PODIUM = new Pose2d(5.5705, 0.0055, Rotation2d.fromDegrees(152.0));
  private static final Pose2d TOP_SHOOTING =
      new Pose2d(3.7705, -2.3945, Rotation2d.fromDegrees(-168.75));
  private static final Pose2d BOTTOM_SHOOTING =
      new Pose2d(5.7705, 1.4055, Rotation2d.fromDegrees(123.75));
  private static final Pose2d FAR_SHOOTING =
      new Pose2d(1.4705, -2.5445, Rotation2d.fromDegrees(-168.75));
  private static final Pose2d PASS_SHOOTING =
      new Pose2d(-1.2295, 2.3555, Rotation2d.fromDegrees(150.0));
  private static final Pose2d AMP = new Pose2d(6.4305, -3.6445, Rotation2d.fromDegrees(90.0));
  private static final Pose2d SOURCE = new Pose2d(-6.8095, 3.1055, Rotation2d.fromDegrees(180.0));

  private PathfindCommands() {}

  /** Mirrors a blue pose across the center of the field unless on the blue alliance. */
  private static Pose2d flipForAlliance(Pose2d bluePose) {
    if (AllianceUtil.isBlue()) return bluePose;
    return new Pose2d(
        -bluePose.getX(), bluePose.getY(), new Rotation2d(Math.PI).minus(bluePose.getRotation()));
  }

  /**
   * Pathfind to the specified blue alliance pose.
   *
   * <p>This is a placeholder which logs the target, stops the drive, and ends right away.
   */
  // TODO: Replace the body with AutoBuilder.pathfindToPoseFlipped once PathPlannerLib supports
  // Commands v3. The 2024 code limited linear acceleration to 4.5 m/s^2 and angular acceleration to
  // that divided by the drive base radius.
  private static Command pathfind(Drive drive, Pose2d bluePose, String name) {
    return drive
        .run(coroutine -> {
          Logger.recordOutput("Pathfind/Target", flipForAlliance(bluePose));
          drive.stop();
        })
        .named("Pathfind" + name);
  }

  /** Run the pathfind command returned by the supplier when this command starts. */
  public static Command selected(Drive drive, Supplier<Command> pathfindSupplier) {
    return drive.run(coroutine -> coroutine.await(pathfindSupplier.get())).named("PathfindShoot");
  }

  /** Pathfind to the center of the subwoofer. */
  public static Command subwooferCenter(Drive drive) {
    return pathfind(drive, SUBWOOFER_CENTER, "SubwooferCenter");
  }

  /** Pathfind to the left side of the subwoofer. */
  public static Command subwooferLeft(Drive drive) {
    return pathfind(drive, SUBWOOFER_LEFT, "SubwooferLeft");
  }

  /** Pathfind to the right side of the subwoofer. */
  public static Command subwooferRight(Drive drive) {
    return pathfind(drive, SUBWOOFER_RIGHT, "SubwooferRight");
  }

  /** Pathfind to the podium. */
  public static Command podium(Drive drive) {
    return pathfind(drive, PODIUM, "Podium");
  }

  /** Pathfind to the top shooting position. */
  public static Command topShooting(Drive drive) {
    return pathfind(drive, TOP_SHOOTING, "TopShooting");
  }

  /** Pathfind to the bottom shooting position. */
  public static Command bottomShooting(Drive drive) {
    return pathfind(drive, BOTTOM_SHOOTING, "BottomShooting");
  }

  /** Pathfind to the far shooting position. */
  public static Command farShooting(Drive drive) {
    return pathfind(drive, FAR_SHOOTING, "FarShooting");
  }

  /** Pathfind to the pass shooting position. */
  public static Command passShooting(Drive drive) {
    return pathfind(drive, PASS_SHOOTING, "PassShooting");
  }

  /** Pathfind to the amp. */
  public static Command amp(Drive drive) {
    return pathfind(drive, AMP, "Amp");
  }

  /** Pathfind to the source. */
  public static Command source(Drive drive) {
    return pathfind(drive, SOURCE, "Source");
  }
}
