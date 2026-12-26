package first.robot.subsystems.arm;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.SingleJointedArmSim;

public class ArmIOSim implements ArmIO {
  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getNeo(2),
          ArmConstants.GEAR_RATIO,
          UnitConversions.lbsToKilograms(18.0) * Math.pow(UnitConversions.inchesToMeters(18.0), 2),
          UnitConversions.inchesToMeters(37.0),
          ArmConstants.MINIMUM.getRadians(),
          ArmConstants.MAXIMUM.getRadians(),
          true,
          Rotation2d.fromDegrees(80.0).getRadians());
  private final PIDController pid = new PIDController(0.0, 0.0, 0.0);

  private boolean closedLoop = false;
  private double ffVolts = 0.0;
  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    if (closedLoop) {
      appliedVolts = Math.clamp(pid.calculate(sim.getAngle()) + ffVolts, -12.0, 12.0);
      sim.setInputVoltage(appliedVolts);
    }

    sim.update(0.02);

    inputs.position = Rotation2d.fromRadians(sim.getAngle());
    inputs.appliedVolts = new double[] {appliedVolts, appliedVolts};
    // Sim current is the total for both motors
    double motorCurrent = sim.getMotorCurrent() / 2.0;
    inputs.currentAmps = new double[] {motorCurrent, motorCurrent};
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
    sim.setInputVoltage(volts);
  }

  @Override
  public void setPosition(Rotation2d angle, double ffVolts) {
    closedLoop = true;
    pid.setSetpoint(angle.getRadians());
    this.ffVolts = ffVolts;
  }

  @Override
  public void configurePID(double kP, double kI, double kD) {
    pid.setPID(kP, kI, kD);
  }
}
