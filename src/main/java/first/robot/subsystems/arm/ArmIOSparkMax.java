package first.robot.subsystems.arm;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.util.SparkUtil;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;

public class ArmIOSparkMax implements ArmIO {
  private final SparkMax leader = new SparkMax(CANPort.CAN_S2, 13, MotorType.kBrushless);
  private final SparkMaxConfig leaderConfig = new SparkMaxConfig();
  private final SparkAbsoluteEncoder encoder = leader.getAbsoluteEncoder();
  private final SparkClosedLoopController controller = leader.getClosedLoopController();
  private final SparkMax follower = new SparkMax(CANPort.CAN_S2, 12, MotorType.kBrushless);

  public ArmIOSparkMax() {
    // Common parameters
    leaderConfig
        .smartCurrentLimit(20, 20)
        .secondaryCurrentLimit(30.0)
        .idleMode(IdleMode.kBrake)
        .voltageCompensation(12);

    // Follower parameters
    SparkMaxConfig followerConfig = new SparkMaxConfig();
    followerConfig.apply(leaderConfig).follow(leader, true);

    // Leader parameters
    leaderConfig.inverted(true);
    leaderConfig.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
    // Read -0.5 to 0.5 rotations so the position is continuous through zero. This is not the zero
    // offset, which is set in REV Hardware Client.
    leaderConfig.absoluteEncoder.inverted(true).rangeOffset(0.0);

    SparkUtil.tryUntilOk(
        5,
        () ->
            leader.configure(
                leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    SparkUtil.tryUntilOk(
        5,
        () ->
            follower.configure(
                followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.position = Rotation2d.fromRotations(encoder.getPosition().get());
    inputs.appliedVolts =
        new double[] {
          leader.getAppliedOutput().get() * leader.getBusVoltage().get(),
          follower.getAppliedOutput().get() * follower.getBusVoltage().get()
        };
    inputs.currentAmps =
        new double[] {leader.getOutputCurrent().get(), follower.getOutputCurrent().get()};
  }

  @Override
  public void setPosition(Rotation2d angle, double ffVolts) {
    controller.setSetpoint(
        angle.getRotations(),
        ControlType.kPosition,
        ClosedLoopSlot.kSlot0,
        ffVolts,
        ArbFFUnits.kVoltage);
  }

  @Override
  public void setVoltage(double volts) {
    leader.setVoltage(volts);
  }

  @Override
  public void configurePID(double kP, double kI, double kD) {
    leaderConfig.closedLoop.pid(kP, kI, kD, ClosedLoopSlot.kSlot0);
    SparkUtil.tryUntilOk(
        5,
        () ->
            leader.configure(
                leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }
}
