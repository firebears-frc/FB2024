package first.robot.commands;

import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.shooter.Shooter;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;

/** Commands to pick up notes and get ready for the next one. */
public class IntakeCommands {
  private IntakeCommands() {}

  /**
   * Pathfind to the source and intake. If stowing the arm is enabled when the command starts, the
   * arm stays stowed until the robot arrives.
   */
  public static Command autoSource(
      Drive drive, Arm arm, Shooter shooter, Intake intake, BooleanSupplier stowArm) {
    Command stowed =
        Command.sequence(
                Command.parallel(PathfindCommands.source(drive), shooter.stop(), arm.stow())
                    .named("DriveToSourceStowed"),
                intake.intake(),
                arm.intake())
            .named("AutoSourceStowed");
    Command lowered =
        Command.parallel(
                PathfindCommands.source(drive), arm.intake(), shooter.stop(), intake.intake())
            .named("AutoSourceLowered");
    return Command.requiring(drive, arm, shooter, intake)
        .executing(coroutine -> coroutine.await(stowArm.getAsBoolean() ? stowed : lowered))
        .named("AutoSource");
  }

  /** Stow the arm if enabled when the command starts, otherwise lower it and start intaking. */
  public static Command resetArm(Arm arm, Intake intake, BooleanSupplier stowArm) {
    Command stow = arm.stow();
    Command lower = arm.intake();
    Command runIntake = intake.intake();
    return Command.requiring(arm, intake)
        .executing(coroutine -> {
          if (stowArm.getAsBoolean()) {
            coroutine.await(stow);
          } else {
            coroutine.await(lower);
            coroutine.await(runIntake);
          }
        })
        .named("ResetArm");
  }
}
