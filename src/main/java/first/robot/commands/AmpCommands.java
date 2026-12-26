package first.robot.commands;

import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.shooter.Shooter;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Time;

/** Commands to prepare for and score in the amp. */
public class AmpCommands {
  private AmpCommands() {}

  /** Prepare the arm and shooter for the amp. */
  public static Command prepare(Arm arm, Shooter shooter) {
    return Command.parallel(arm.amp(), shooter.amp()).named("PrepareAmp");
  }

  /** Prepare for the amp while driving with the joystick and holding the specified heading. */
  public static Command orbit(
      Drive drive,
      Arm arm,
      Shooter shooter,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> headingSupplier) {
    return Command.parallel(
            DriveCommands.joystickDriveAtAngle(drive, xSupplier, ySupplier, headingSupplier),
            arm.amp(),
            shooter.amp())
        .named("OrbitAmp");
  }

  /** Prepare for the amp while pathfinding to it. */
  public static Command auto(Drive drive, Arm arm, Shooter shooter) {
    return Command.parallel(PathfindCommands.amp(drive), arm.amp(), shooter.amp()).named("AutoAmp");
  }

  /** Feed the note into the amp for the specified time, then stop the shooter and intake. */
  public static Command score(Shooter shooter, Intake intake, Time feedTime) {
    return Command.sequence(
            intake.intake(),
            Command.waitFor(feedTime).named("FeedAmp"),
            shooter.stop(),
            intake.stop())
        .named("ScoreAmp");
  }
}
