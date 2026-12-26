package first.robot.subsystems.shooter;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.util.SparkUtil;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.util.UnitConversions;

public class ShooterIOSparkMax implements ShooterIO {
  private final SparkMax topMotor = new SparkMax(CANPort.CAN_S2, 10, MotorType.kBrushless);
  private final RelativeEncoder topEncoder = topMotor.getEncoder();
  private final SparkClosedLoopController topController = topMotor.getClosedLoopController();
  private final SparkMax bottomMotor = new SparkMax(CANPort.CAN_S2, 11, MotorType.kBrushless);
  private final RelativeEncoder bottomEncoder = bottomMotor.getEncoder();
  private final SparkClosedLoopController bottomController = bottomMotor.getClosedLoopController();

  // Each direction has its own slot, limited to output in that direction only. The output drops to
  // zero instead of reversing when the wheels are too fast, so they always coast down.
  private static final ClosedLoopSlot FORWARD_SLOT = ClosedLoopSlot.kSlot0;
  private static final ClosedLoopSlot REVERSE_SLOT = ClosedLoopSlot.kSlot1;

  // Both motors share the same configuration
  private final SparkMaxConfig config = new SparkMaxConfig();

  public ShooterIOSparkMax() {
    config
        .smartCurrentLimit(50, 30)
        .secondaryCurrentLimit(60.0)
        .voltageCompensation(12.0)
        .inverted(false)
        .idleMode(IdleMode.kCoast);
    config.closedLoop.outputRange(0.0, 1.0, FORWARD_SLOT);
    config.closedLoop.outputRange(-1.0, 0.0, REVERSE_SLOT);
    // Only integrate within 100 motor RPM of the setpoint to prevent windup during spin up
    config.closedLoop.iZone(100.0, FORWARD_SLOT);
    config.closedLoop.iZone(100.0, REVERSE_SLOT);

    SparkUtil.tryUntilOk(
        5,
        () ->
            topMotor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    SparkUtil.tryUntilOk(
        5,
        () ->
            bottomMotor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.positionsRadians =
        new double[] {
          UnitConversions.rotationsToRadians(
              topEncoder.getPosition().get() / ShooterConstants.GEAR_RATIO),
          UnitConversions.rotationsToRadians(
              bottomEncoder.getPosition().get() / ShooterConstants.GEAR_RATIO)
        };
    inputs.velocitiesRadPerSec =
        new double[] {
          UnitConversions.rotationsPerMinuteToRadiansPerSecond(
              topEncoder.getVelocity().get() / ShooterConstants.GEAR_RATIO),
          UnitConversions.rotationsPerMinuteToRadiansPerSecond(
              bottomEncoder.getVelocity().get() / ShooterConstants.GEAR_RATIO)
        };
    inputs.appliedVolts =
        new double[] {
          topMotor.getAppliedOutput().get() * topMotor.getBusVoltage().get(),
          bottomMotor.getAppliedOutput().get() * bottomMotor.getBusVoltage().get()
        };
    inputs.currentAmps =
        new double[] {topMotor.getOutputCurrent().get(), bottomMotor.getOutputCurrent().get()};
  }

  @Override
  public void setVoltage(double volts) {
    topMotor.setVoltage(volts);
    bottomMotor.setVoltage(volts);
  }

  @Override
  public void setVelocity(double velocityRadPerSec, double ffVolts) {
    double motorRPM =
        UnitConversions.radiansPerSecondToRotationsPerMinute(velocityRadPerSec)
            * ShooterConstants.GEAR_RATIO;
    ClosedLoopSlot slot = velocityRadPerSec < 0.0 ? REVERSE_SLOT : FORWARD_SLOT;
    topController.setSetpoint(motorRPM, ControlType.kVelocity, slot, ffVolts, ArbFFUnits.kVoltage);
    bottomController.setSetpoint(
        motorRPM, ControlType.kVelocity, slot, ffVolts, ArbFFUnits.kVoltage);
  }

  @Override
  public void stop() {
    topMotor.stopMotor();
    bottomMotor.stopMotor();
  }

  @Override
  public void configurePID(double kP, double kI, double kD) {
    config.closedLoop.pid(kP, kI, kD, FORWARD_SLOT);
    config.closedLoop.pid(kP, kI, kD, REVERSE_SLOT);
    SparkUtil.tryUntilOk(
        5,
        () ->
            topMotor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    SparkUtil.tryUntilOk(
        5,
        () ->
            bottomMotor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }
}
