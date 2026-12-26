package first.robot.subsystems.shooter;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;

public class ShooterIOSim implements ShooterIO {
  private static final DCMotor GEARBOX = DCMotor.getNeo(2);
  private final FlywheelSim sim =
      new FlywheelSim(
          Models.angularVelocityFromPhysicalConstants(GEARBOX, 0.004, ShooterConstants.GEAR_RATIO),
          GEARBOX);
  private final PIDController pid = new PIDController(0.0, 0.0, 0.0);

  private boolean closedLoop = false;
  private double ffVolts = 0.0;
  private double appliedVolts = 0.0;
  private double positionRadians = 0.0;

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    if (closedLoop) {
      // Only allow output in the direction of the setpoint, matching the real motors
      boolean reverse = pid.getSetpoint() < 0.0;
      appliedVolts =
          Math.clamp(
              pid.calculate(sim.getAngularVelocity()) + ffVolts,
              reverse ? -12.0 : 0.0,
              reverse ? 0.0 : 12.0);
      sim.setInputVoltage(appliedVolts);
    }

    sim.update(0.02);

    positionRadians += sim.getAngularVelocity() * 0.02;

    inputs.positionsRadians = new double[] {positionRadians, positionRadians};
    inputs.velocitiesRadPerSec = new double[] {sim.getAngularVelocity(), sim.getAngularVelocity()};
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
  public void setVelocity(double velocityRadPerSec, double ffVolts) {
    closedLoop = true;
    pid.setSetpoint(velocityRadPerSec);
    this.ffVolts = ffVolts;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }

  @Override
  public void configurePID(double kP, double kI, double kD) {
    pid.setPID(kP, kI, kD);
  }
}
