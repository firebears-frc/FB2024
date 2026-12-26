package first.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import first.robot.util.SparkUtil;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.math.util.UnitConversions;

public class IntakeIOSparkFlex implements IntakeIO {
  private final SparkFlex motor = new SparkFlex(CANPort.CAN_S2, 9, MotorType.kBrushless);
  private final SparkFlexConfig config = new SparkFlexConfig();
  private final RelativeEncoder encoder = motor.getEncoder();
  private final SparkClosedLoopController controller = motor.getClosedLoopController();
  private final DigitalInput sensor = new DigitalInput(0);

  public IntakeIOSparkFlex() {
    config
        .smartCurrentLimit(80, 20)
        .secondaryCurrentLimit(100.0)
        .voltageCompensation(12.0)
        .inverted(true)
        .idleMode(IdleMode.kBrake);

    SparkUtil.tryUntilOk(
        5,
        () ->
            motor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.velocityRadPerSec =
        UnitConversions.rotationsPerMinuteToRadiansPerSecond(
            encoder.getVelocity().get() / IntakeConstants.GEAR_RATIO);
    inputs.appliedVolts = motor.getAppliedOutput().get() * motor.getBusVoltage().get();
    inputs.currentAmps = motor.getOutputCurrent().get();
    inputs.beamBrake = sensor.get();
  }

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(volts);
  }

  @Override
  public void setVelocity(double velocityRadPerSec, double ffVolts) {
    controller.setSetpoint(
        UnitConversions.radiansPerSecondToRotationsPerMinute(velocityRadPerSec)
            * IntakeConstants.GEAR_RATIO,
        ControlType.kVelocity,
        ClosedLoopSlot.kSlot0,
        ffVolts,
        ArbFFUnits.kVoltage);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }

  @Override
  public void configurePID(double kP, double kI, double kD) {
    config.closedLoop.pid(kP, kI, kD, ClosedLoopSlot.kSlot0);
    SparkUtil.tryUntilOk(
        5,
        () ->
            motor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }
}
