package first.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;

@GenerateBlank
public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    public double[] positionsRadians = new double[0];
    public double[] velocitiesRadPerSec = new double[0];
    public double[] appliedVolts = new double[0];
    public double[] currentAmps = new double[0];
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ShooterIOInputs inputs) {}

  /** Run open loop at the specified voltage. */
  public default void setVoltage(double volts) {}

  /** Run closed loop at the specified velocity. */
  public default void setVelocity(double velocityRadPerSec, double ffVolts) {}

  /** Stop in open loop. */
  public default void stop() {}

  /** Set velocity PID constants. */
  public default void configurePID(double kP, double kI, double kD) {}
}
