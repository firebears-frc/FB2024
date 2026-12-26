// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot;

import first.robot.commands.DriveCommands;
import first.robot.commands.PathfindCommands;
import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.arm.ArmIO;
import first.robot.subsystems.arm.ArmIOSim;
import first.robot.subsystems.arm.ArmIOSparkMax;
import first.robot.subsystems.conductor.Conductor;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.GyroIOBlank;
import first.robot.subsystems.drive.GyroIOSystemcore;
import first.robot.subsystems.drive.ModuleIOBlank;
import first.robot.subsystems.drive.ModuleIOSim;
import first.robot.subsystems.drive.ModuleIOSpark;
import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.intake.IntakeIO;
import first.robot.subsystems.intake.IntakeIOSim;
import first.robot.subsystems.intake.IntakeIOSparkFlex;
import first.robot.subsystems.shooter.Shooter;
import first.robot.subsystems.shooter.ShooterIO;
import first.robot.subsystems.shooter.ShooterIOSim;
import first.robot.subsystems.shooter.ShooterIOSparkMax;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOPhotonVision;
import first.robot.subsystems.vision.VisionIOSim;
import first.robot.util.AllianceUtil;
import first.robot.util.OpModeChooser;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Time;
import org.wpilib.vision.stream.CameraServer;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Mechanisms
  private final Drive drive;
  private final Arm arm;
  private final Shooter shooter;
  private final Intake intake;

  // Classes
  private final Conductor conductor;
  private final List<Vision> visions;

  // Controller
  private final CommandGamepad controller = new CommandGamepad(0);

  // Dashboard inputs
  private final OpModeChooser<Command> autoChooser;
  private final Selectable<Command> shootChooser;
  private final TunableBoolean armMode;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        drive =
            new Drive(
                new GyroIOSystemcore(),
                new ModuleIOSpark(0),
                new ModuleIOSpark(1),
                new ModuleIOSpark(2),
                new ModuleIOSpark(3));
        visions =
            List.of(
                new Vision(
                    "Front",
                    new VisionIOPhotonVision("Front"),
                    VisionConstants.FRONT_CAMERA_OFFSET,
                    drive::addVisionMeasurement),
                new Vision(
                    "RearLeft",
                    new VisionIOPhotonVision("RearLeft"),
                    VisionConstants.REAR_LEFT_CAMERA_OFFSET,
                    drive::addVisionMeasurement),
                new Vision(
                    "RearRight",
                    new VisionIOPhotonVision("RearRight"),
                    VisionConstants.REAR_RIGHT_CAMERA_OFFSET,
                    drive::addVisionMeasurement));
        conductor = new Conductor(drive::getPose);
        arm = new Arm(new ArmIOSparkMax(), conductor::getArmAngle);
        shooter = new Shooter(new ShooterIOSparkMax(), conductor::getShooterRPM);
        intake = new Intake(new IntakeIOSparkFlex());

        // Stream the USB driver camera to the dashboard
        CameraServer.startAutomaticCapture().setResolution(320, 240);
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIOBlank(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        visions =
            List.of(
                new Vision(
                    "Front",
                    new VisionIOSim(
                        "Front", VisionConstants.FRONT_CAMERA_OFFSET, drive::getOdometryPose),
                    VisionConstants.FRONT_CAMERA_OFFSET,
                    drive::addVisionMeasurement),
                new Vision(
                    "RearLeft",
                    new VisionIOSim(
                        "RearLeft",
                        VisionConstants.REAR_LEFT_CAMERA_OFFSET,
                        drive::getOdometryPose),
                    VisionConstants.REAR_LEFT_CAMERA_OFFSET,
                    drive::addVisionMeasurement),
                new Vision(
                    "RearRight",
                    new VisionIOSim(
                        "RearRight",
                        VisionConstants.REAR_RIGHT_CAMERA_OFFSET,
                        drive::getOdometryPose),
                    VisionConstants.REAR_RIGHT_CAMERA_OFFSET,
                    drive::addVisionMeasurement));
        conductor = new Conductor(drive::getPose);
        arm = new Arm(new ArmIOSim(), conductor::getArmAngle);
        shooter = new Shooter(new ShooterIOSim(), conductor::getShooterRPM);
        intake = new Intake(new IntakeIOSim());
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIOBlank(),
                new ModuleIOBlank(),
                new ModuleIOBlank(),
                new ModuleIOBlank(),
                new ModuleIOBlank());
        visions =
            List.of(
                new Vision(
                    "Front",
                    new VisionIO() {},
                    VisionConstants.FRONT_CAMERA_OFFSET,
                    drive::addVisionMeasurement),
                new Vision(
                    "RearLeft",
                    new VisionIO() {},
                    VisionConstants.REAR_LEFT_CAMERA_OFFSET,
                    drive::addVisionMeasurement),
                new Vision(
                    "RearRight",
                    new VisionIO() {},
                    VisionConstants.REAR_RIGHT_CAMERA_OFFSET,
                    drive::addVisionMeasurement));
        conductor = new Conductor(drive::getPose);
        arm = new Arm(new ArmIO() {}, conductor::getArmAngle);
        shooter = new Shooter(new ShooterIO() {}, conductor::getShooterRPM);
        intake = new Intake(new IntakeIO() {});
        break;
    }

    // Set up auto routines
    // TODO: Enable PathPlanner AutoBuilder once PathPlannerLib supports Commands v3
    autoChooser = new OpModeChooser<>(RobotMode.AUTONOMOUS);
    autoChooser.addDefault("None", Command.noRequirements(coroutine -> {}).named("None"));

    // Set up SysId routines
    autoChooser.add(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.add(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.add(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add("Arm SysId (QF)", arm.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add("Arm SysId (QR)", arm.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add("Arm SysId (DF)", arm.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add("Arm SysId (DR)", arm.sysIdDynamic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add("Shooter SysId (QF)", shooter.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add("Shooter SysId (QR)", shooter.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add("Shooter SysId (DF)", shooter.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add("Shooter SysId (DR)", shooter.sysIdDynamic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add("Intake SysId (QF)", intake.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add("Intake SysId (QR)", intake.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add("Intake SysId (DF)", intake.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add("Intake SysId (DR)", intake.sysIdDynamic(SysIdRoutine.Direction.REVERSE));

    // Set up shoot positions, selected on the dashboard
    shootChooser = new Selectable<>();
    shootChooser.addDefault("Subwoofer Center", PathfindCommands.subwooferCenter(drive));
    shootChooser.add("Subwoofer Left", PathfindCommands.subwooferLeft(drive));
    shootChooser.add("Subwoofer Right", PathfindCommands.subwooferRight(drive));
    shootChooser.add("Top", PathfindCommands.topShooting(drive));
    shootChooser.add("Bottom", PathfindCommands.bottomShooting(drive));
    shootChooser.add("Far", PathfindCommands.farShooting(drive));
    shootChooser.add("Pass", PathfindCommands.passShooting(drive));
    shootChooser.add("Podium", PathfindCommands.podium(drive));
    Tunables.publish("Shoot Modes", shootChooser);

    armMode = Tunables.addBoolean("Stow Arm", false);

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in CommandGenericHID's subclasses for {@link
   * CommandGamepad Gamepad} gamepads or flight joysticks.
   */
  private void configureButtonBindings() {
    // Disable Gamepad's built-in per-axis deadbands (0.1 by default) so DriveCommands
    // can apply a radial deadband to the left stick without double-deadbanding or
    // snapping near-cardinal inputs to the axes.
    controller.getGamepad().setLeftXDeadband(0.0);
    controller.getGamepad().setLeftYDeadband(0.0);
    controller.getGamepad().setRightXDeadband(0.0);
    controller.getGamepad().setRightYDeadband(0.0);

    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Toggle X pattern when the left stick is pressed
    controller
        .leftStick()
        .toggleOnTrue(
            drive
                .run(coroutine -> {
                  drive.stopWithX();
                  coroutine.park();
                })
                .whenCanceled(drive::stop)
                .named("Turtle"));

    // Reset the gyro when the right stick is pressed, with the robot facing away from the driver
    controller
        .rightStick()
        .onTrue(
            Command.noRequirements(coroutine ->
                    drive.setPose(new Pose2d(drive.getPose().getTranslation(), getDriverForward())))
                .named("ResetGyro"));

    // The release bindings below use fallingEdge instead of onFalse, since onFalse also runs when
    // the code starts while enabled, such as after a restart mid-match

    // Prepare for the amp while the left trigger is held, then score when it is released
    controller
        .leftTrigger()
        .onTrue(Command.parallel(arm.amp(), shooter.amp()).named("PrepareAmp"))
        .fallingEdge()
        .onTrue(
            Command.sequence(scoreAmp(Units.Seconds.of(1.0)), resetArm())
                .named("ScoreAmpAndReset"));

    // Prepare for the speaker while the right trigger is held, then shoot when it is released
    controller
        .rightTrigger()
        .onTrue(Command.parallel(arm.speaker(), shooter.speaker()).named("PrepareSpeaker"))
        .fallingEdge()
        .onTrue(Command.sequence(shootSpeaker(), resetArm()).named("ShootSpeakerAndReset"));

    // Same as the left trigger, but also aim the robot at the amp
    controller
        .leftBumper()
        .whileTrue(
            Command.parallel(
                    DriveCommands.joystickDriveAtAngle(
                        drive,
                        () -> -controller.getLeftY(),
                        () -> -controller.getLeftX(),
                        conductor::getAmpHeading),
                    arm.amp(),
                    shooter.amp())
                .named("OrbitAmp"))
        .fallingEdge()
        .onTrue(scoreAmp(Units.Seconds.of(0.35)));

    // Same as the right trigger, but also aim the robot at the speaker
    controller
        .rightBumper()
        .whileTrue(
            Command.parallel(
                    DriveCommands.joystickDriveAtAngle(
                        drive,
                        () -> -controller.getLeftY(),
                        () -> -controller.getLeftX(),
                        conductor::getSpeakerHeading),
                    arm.speaker(),
                    shooter.speaker())
                .named("OrbitSpeaker"))
        .fallingEdge()
        .onTrue(shootSpeaker());

    // Pathfind to the amp and prepare for it while the left face button is held, then score when it
    // is released
    controller
        .faceLeft()
        .whileTrue(
            Command.parallel(PathfindCommands.amp(drive), arm.amp(), shooter.amp())
                .named("AutoAmp"))
        .fallingEdge()
        .onTrue(scoreAmp(Units.Seconds.of(0.35)));

    // Pathfind to the selected position and prepare for the speaker while the right face button is
    // held, then shoot when it is released
    controller
        .faceRight()
        .whileTrue(
            Command.parallel(pathfindShoot(), arm.speaker(), shooter.speaker())
                .named("AutoSpeaker"))
        .fallingEdge()
        .onTrue(shootSpeaker());

    // Pathfind to the source and intake while the down face button is held
    controller.faceDown().whileTrue(autoSource()).fallingEdge().onTrue(intake.stop());
  }

  /**
   * Returns the heading facing away from the driver. Zero faces the blue alliance wall, so this is
   * 0° for red and 180° for blue.
   */
  private static Rotation2d getDriverForward() {
    return AllianceUtil.isBlue() ? Rotation2d.fromDegrees(180.0) : Rotation2d.ZERO;
  }

  /** Returns a command to feed the note into the amp, then stop the shooter and intake. */
  private Command scoreAmp(Time feedTime) {
    return Command.sequence(
            intake.intake(),
            Command.waitFor(feedTime).named("FeedAmp"),
            shooter.stop(),
            intake.stop())
        .named("ScoreAmp");
  }

  /** Returns a command to feed the note into the shooter, then stop the shooter and intake. */
  private Command shootSpeaker() {
    return Command.sequence(
            intake.shoot(),
            Command.waitFor(Units.Seconds.of(0.35)).named("FeedSpeaker"),
            shooter.stop(),
            intake.stop())
        .named("ShootSpeaker");
  }

  /** Returns a command to pathfind to the shoot position selected when the command starts. */
  private Command pathfindShoot() {
    return drive
        .run(coroutine -> coroutine.await(shootChooser.getSelected()))
        .named("PathfindShoot");
  }

  /**
   * Returns a command to pathfind to the source and intake. If stowing the arm is enabled on the
   * dashboard, the arm stays stowed until the robot arrives.
   */
  private Command autoSource() {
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
        .executing(coroutine -> coroutine.await(armMode.get() ? stowed : lowered))
        .named("AutoSource");
  }

  /** Returns a command to stow the arm if enabled on the dashboard, otherwise start intaking. */
  private Command resetArm() {
    Command stowArm = arm.stow();
    Command lowerArm = arm.intake();
    Command runIntake = intake.intake();
    return Command.requiring(arm, intake)
        .executing(coroutine -> {
          if (armMode.get()) {
            coroutine.await(stowArm);
          } else {
            coroutine.await(lowerArm);
            coroutine.await(runIntake);
          }
        })
        .named("ResetArm");
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
