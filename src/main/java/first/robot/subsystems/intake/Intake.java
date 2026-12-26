package first.robot.subsystems.intake;

import first.robot.Constants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.Units;

public class Intake implements Mechanism {
  private final TunableDouble intakeSpeedInput = Tunables.addDouble("Intake/Intake Speed", 2000.0);
  private final TunableDouble shootSpeedInput = Tunables.addDouble("Intake/Shoot Speed", 2625.0);
  private final TunableDouble ejectSpeedInput = Tunables.addDouble("Intake/Eject Speed", -1375.0);

  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private final SimpleMotorFeedforward ffModel;
  private final SysIdRoutine sysId;

  @AutoLogOutput(key = "Intake/HasNote")
  private boolean hasNote;

  /** Creates a new Intake. */
  public Intake(IntakeIO io) {
    this.io = io;

    // Switch constants based on mode (the physics simulator is treated as a
    // separate robot with different tuning)
    switch (Constants.currentMode) {
      case REAL:
      case REPLAY:
        ffModel = new SimpleMotorFeedforward(0.1, 0.0252);
        io.configurePID(0.0001, 0.0, 0.0);
        break;
      case SIM:
        ffModel = new SimpleMotorFeedforward(0.0, 0.03);
        io.configurePID(0.1, 0.0, 0.0);
        break;
      default:
        ffModel = new SimpleMotorFeedforward(0.0, 0.0);
        break;
    }

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                SysIdRoutine.Config.DEFAULT_RAMP_RATE,
                SysIdRoutine.Config.DEFAULT_STEP_VOLTAGE,
                SysIdRoutine.Config.DEFAULT_TIMEOUT,
                state -> Logger.recordOutput("Intake/SysIdState", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                voltage -> runVolts(voltage.in(Units.Volts)), null, this));

    // Register periodic method with scheduler
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    // Stop the intake if we have a note
    if (inputs.beamBrake && !hasNote) {
      stopIntake();
      hasNote = true;
    } else if (!inputs.beamBrake) {
      hasNote = false;
    }
  }

  /** Run open loop at the specified voltage. */
  private void runVolts(double volts) {
    io.setVoltage(volts);
  }

  /** Run closed loop at the specified velocity. */
  private void runVelocity(double velocityRPM) {
    var velocityRadPerSec = UnitConversions.rotationsPerMinuteToRadiansPerSecond(velocityRPM);
    io.setVelocity(velocityRadPerSec, ffModel.calculate(velocityRadPerSec));

    // Log Intake setpoint
    Logger.recordOutput("Intake/SetpointRPM", velocityRPM);
  }

  /** Stops the intake. */
  private void stopIntake() {
    io.stop();
  }

  /** Returns the current velocity in RPM. */
  @AutoLogOutput
  private double getVelocityRPM() {
    return UnitConversions.radiansPerSecondToRotationsPerMinute(inputs.velocityRadPerSec);
  }

  /** Returns a command to run the intake at intake speed. */
  public Command intake() {
    return run(coroutine -> runVelocity(intakeSpeedInput.get())).named("IntakeIntake");
  }

  /** Returns a command to run the intake at shoot speed. */
  public Command shoot() {
    return run(coroutine -> runVelocity(shootSpeedInput.get())).named("IntakeShoot");
  }

  /** Returns a command to run the intake at eject speed. */
  public Command eject() {
    return run(coroutine -> runVelocity(ejectSpeedInput.get())).named("IntakeEject");
  }

  /** Returns a command to stop the intake. */
  public Command stop() {
    return run(coroutine -> stopIntake()).named("IntakeStop");
  }

  /** Returns a command to run the intake at intake speed until it has a note. */
  public Command autoIntake() {
    return run(
            coroutine -> {
              runVelocity(intakeSpeedInput.get());
              coroutine.wait(Units.Seconds.of(0.05));
              coroutine.waitUntil(() -> hasNote);
            })
        .named("IntakeAutoIntake");
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysId.quasistatic(direction);
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }
}
