package first.robot.subsystems.intake;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

public class IntakeIOSim implements IntakeIO {
  private static final DCMotor GEARBOX = DCMotor.getNeoVortex(1);
  private final FlywheelSim sim =
      new FlywheelSim(
          Models.angularVelocityFromPhysicalConstants(GEARBOX, 0.001, IntakeConstants.GEAR_RATIO),
          GEARBOX);
  private final PIDController pid = new PIDController(0.0, 0.0, 0.0);
  private final TunableBoolean beakBrakeSim =
      Tunables.addBoolean("Intake/Beam Brake Simulation", false);

  private boolean closedLoop = false;
  private double ffVolts = 0.0;
  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    if (closedLoop) {
      appliedVolts = Math.clamp(pid.calculate(sim.getAngularVelocity()) + ffVolts, -12.0, 12.0);
      sim.setInputVoltage(appliedVolts);
    }

    sim.update(0.02);

    inputs.velocityRadPerSec = sim.getAngularVelocity();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getMotorCurrent();
    inputs.beamBrake = beakBrakeSim.get();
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
