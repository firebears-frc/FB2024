package first.robot.commands;

import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.shooter.Shooter;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Time;

/** Commands to prepare for and shoot at the speaker. */
public class SpeakerCommands {
  private static final Time FEED_TIME = Units.Seconds.of(0.35);

  private SpeakerCommands() {}

  /** Prepare the arm and shooter for the speaker. */
  public static Command prepare(Arm arm, Shooter shooter) {
    return Command.parallel(arm.speaker(), shooter.speaker()).named("PrepareSpeaker");
  }

  /** Prepare for the speaker while driving with the joystick and holding the specified heading. */
  public static Command orbit(
      Drive drive,
      Arm arm,
      Shooter shooter,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> headingSupplier) {
    return Command.parallel(
            DriveCommands.joystickDriveAtAngle(drive, xSupplier, ySupplier, headingSupplier),
            arm.speaker(),
            shooter.speaker())
        .named("OrbitSpeaker");
  }

  /**
   * Prepare for the speaker while pathfinding to a shoot position. The position is read from the
   * supplier when the command starts.
   */
  public static Command auto(
      Drive drive, Arm arm, Shooter shooter, Supplier<Command> pathfindSupplier) {
    return Command.parallel(
            PathfindCommands.selected(drive, pathfindSupplier), arm.speaker(), shooter.speaker())
        .named("AutoSpeaker");
  }

  /** Feed the note into the shooter, then stop the shooter and intake. */
  public static Command shoot(Shooter shooter, Intake intake) {
    return Command.sequence(
            intake.shoot(),
            Command.waitFor(FEED_TIME).named("FeedSpeaker"),
            shooter.stop(),
            intake.stop())
        .named("ShootSpeaker");
  }
}
