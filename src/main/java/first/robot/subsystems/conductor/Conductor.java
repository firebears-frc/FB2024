package first.robot.subsystems.conductor;

import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public class Conductor {
  private static final class Constants {
    // Field positions, with the origin at the center and +X toward the blue alliance wall
    public static final Translation2d BLUE_SPEAKER = new Translation2d(8.2705, -1.4445);
    public static final Translation2d RED_SPEAKER = new Translation2d(-8.2705, -1.4445);
    public static final Translation2d BLUE_AMP = new Translation2d(6.4305, -4.0945);
    public static final Translation2d RED_AMP = new Translation2d(-6.4305, -4.0945);
  }

  private final List<Shot> shots =
      List.of(
          new Shot("Subwoofer", 1.29, 14.50, 2400.00), // Tuned subwoofer shot
          new Shot("Podium", 2.94, 20.00, 3200.00), // Not tuned podium shot
          new Shot("Bottom", 3.75, 33.75, 3300.00), // Partially tuned bottom side shot
          new Shot("Top", 4.68, 35.00, 3300.00), // Not tuned top side shot
          new Shot("Far", 6.60, 36.25, 3300.00) // Not tuned far shot
          );

  private final Supplier<Pose2d> poseSupplier;

  @AutoLogOutput(key = "Conductor/SpeakerTranslation")
  private Translation2d speakerTranslation;

  private Rotation2d armAngle;
  private double shooterRPM;

  public Conductor(Supplier<Pose2d> poseSupplier) {
    this.poseSupplier = poseSupplier;

    // Register periodic method with scheduler
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  @AutoLogOutput(key = "Conductor/SpeakerDistance")
  private double getSpeakerDistance() {
    return Math.abs(speakerTranslation.getNorm());
  }

  @AutoLogOutput(key = "Conductor/SpeakerHeading")
  public Optional<Rotation2d> getSpeakerHeading() {
    return speakerTranslation.getAngle();
  }

  @AutoLogOutput(key = "Conductor/AmpHeading")
  public Optional<Rotation2d> getAmpHeading() {
    return poseSupplier.get().getTranslation().minus(getAmpPosition()).getAngle();
  }

  @AutoLogOutput(key = "Conductor/ArmAngle")
  public Rotation2d getArmAngle() {
    return armAngle;
  }

  @AutoLogOutput(key = "Conductor/ShooterRPM")
  public double getShooterRPM() {
    return shooterRPM;
  }

  @AutoLogOutput(key = "Conductor/SpeakerPosition")
  private Translation2d getSpeakerPosition() {
    return MatchState.getAlliance().equals(Optional.of(Alliance.BLUE))
        ? Constants.BLUE_SPEAKER
        : Constants.RED_SPEAKER;
  }

  @AutoLogOutput(key = "Conductor/AmpPosition")
  private Translation2d getAmpPosition() {
    return MatchState.getAlliance().equals(Optional.of(Alliance.BLUE))
        ? Constants.BLUE_AMP
        : Constants.RED_AMP;
  }

  private void periodic() {
    speakerTranslation = poseSupplier.get().getTranslation().minus(getSpeakerPosition());

    // Reconstruct the interpolator every loop iteration to ensure that any changes to the tunables
    // are reflected.
    Interpolator interpolator = new Interpolator();
    interpolator.putAll(shots);

    armAngle = interpolator.angle(getSpeakerDistance());
    shooterRPM = interpolator.speed(getSpeakerDistance());
  }

  private static final class Shot {
    private final TunableDouble distance;
    private final TunableDouble angle;
    private final TunableDouble speed;

    public Shot(String name, double defaultDistance, double defaultAngle, double defaultSpeed) {
      distance = Tunables.addDouble("Conductor/" + name + "/Distance", defaultDistance);
      angle = Tunables.addDouble("Conductor/" + name + "/Angle", defaultAngle);
      speed = Tunables.addDouble("Conductor/" + name + "/Speed", defaultSpeed);
    }

    public double distance() {
      return distance.get();
    }

    public double angle() {
      return angle.get();
    }

    public double speed() {
      return speed.get();
    }
  }

  private static final class Interpolator {
    private final InterpolatingDoubleTreeMap angleInterpolator = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap speedInterpolator = new InterpolatingDoubleTreeMap();

    public void putAll(List<Shot> shots) {
      for (Shot shot : shots) {
        angleInterpolator.put(shot.distance(), shot.angle());
        speedInterpolator.put(shot.distance(), shot.speed());
      }
    }

    public Rotation2d angle(double distance) {
      return Rotation2d.fromDegrees(angleInterpolator.get(distance));
    }

    public double speed(double distance) {
      return speedInterpolator.get(distance);
    }
  }
}
