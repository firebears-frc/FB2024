package first.robot.subsystems.shooter;

import first.robot.Constants;
import java.util.Arrays;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.Units;

public class Shooter implements Mechanism {
  private static enum State {
    STOPPED,
    SPEAKER,
    AMP,
    EJECT,
    SYSID
  }

  private final TunableDouble ampInput = Tunables.addDouble("Shooter/Amp Speed", 625.0);
  private final TunableDouble ejectInput = Tunables.addDouble("Shooter/Eject Speed", -625.0);

  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
  private final SimpleMotorFeedforward ffModel;
  private final Debouncer debouncer = new Debouncer(0.2);
  private final DoubleSupplier speedSupplier;
  private final SysIdRoutine sysId;

  @AutoLogOutput(key = "Shooter/State")
  private State state = State.STOPPED;

  @AutoLogOutput(key = "Shooter/Setpoint")
  private double setpoint = 0.0;

  /** Creates a new Shooter. */
  public Shooter(ShooterIO io, DoubleSupplier speedSupplier) {
    this.io = io;
    this.speedSupplier = speedSupplier;

    // Switch constants based on mode (the physics simulator is treated as a
    // separate robot with different tuning)
    switch (Constants.currentMode) {
      case REAL:
      case REPLAY:
        ffModel = new SimpleMotorFeedforward(0.0, 0.0322);
        io.configurePID(0.0003, 0.0000001, 0.0);
        break;
      case SIM:
        ffModel = new SimpleMotorFeedforward(0.0, 0.03);
        io.configurePID(0.5, 0.0, 0.0);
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
                state -> Logger.recordOutput("Shooter/SysIdState", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                voltage -> runVolts(voltage.in(Units.Volts)), null, this));

    // Register periodic method with scheduler
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);

    switch (state) {
      case AMP:
        runVelocity(ampInput.get());
        break;
      case EJECT:
        runVelocity(ejectInput.get());
        break;
      case SPEAKER:
        runVelocity(speedSupplier.getAsDouble());
        break;
      case STOPPED:
        stopShooter();
        break;
      case SYSID:
        // The SysId command controls the voltage directly, don't run closed loop
        break;
    }
  }

  @AutoLogOutput(key = "Shooter/Speed")
  private double getSpeed() {
    return UnitConversions.radiansPerSecondToRotationsPerMinute(
        Arrays.stream(inputs.velocitiesRadPerSec).average().orElse(0.0));
  }

  @AutoLogOutput(key = "Shooter/Error")
  private double getError() {
    return getSpeed() - setpoint;
  }

  @AutoLogOutput(key = "Shooter/AtSpeed")
  private boolean atSpeed() {
    return Math.abs(getError()) < 100.0;
  }

  @AutoLogOutput(key = "Shooter/OnTarget")
  private boolean onTarget() {
    return debouncer.calculate(atSpeed());
  }

  /** Run open loop at the specified voltage. */
  private void runVolts(double volts) {
    io.setVoltage(volts);
  }

  /** Run closed loop at the specified velocity. */
  private void runVelocity(double velocityRPM) {
    double velocityRadPerSec = UnitConversions.rotationsPerMinuteToRadiansPerSecond(velocityRPM);
    io.setVelocity(velocityRadPerSec, ffModel.calculate(velocityRadPerSec));

    setpoint = velocityRPM;
  }

  /** Stops the shooter. */
  private void stopShooter() {
    state = State.STOPPED;
    io.stop();
  }

  /** Returns a command to run the shooter at the specified state, ending once it is on target. */
  private Command stateCommand(State state, String name) {
    return run(
            coroutine -> {
              this.state = state;
              // Give the setpoint and debouncer time to update before checking the target
              coroutine.wait(Units.Seconds.of(0.25));
              coroutine.waitUntil(this::onTarget);
            })
        .named(name);
  }

  /** Returns a command to run the shooter at speaker state. */
  public Command speaker() {
    return stateCommand(State.SPEAKER, "ShooterSpeaker");
  }

  /** Returns a command to run the shooter at amp state. */
  public Command amp() {
    return stateCommand(State.AMP, "ShooterAmp");
  }

  /** Returns a command to run the shooter at eject state. */
  public Command eject() {
    return stateCommand(State.EJECT, "ShooterEject");
  }

  /** Returns a command to stop the shooter. */
  public Command stop() {
    return run(coroutine -> stopShooter()).named("ShooterStop");
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysIdCommand(
        sysId.quasistatic(direction),
        "ShooterSysIdQuasistatic"
            + (direction == SysIdRoutine.Direction.FORWARD ? "Forward" : "Reverse"));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysIdCommand(
        sysId.dynamic(direction),
        "ShooterSysIdDynamic"
            + (direction == SysIdRoutine.Direction.FORWARD ? "Forward" : "Reverse"));
  }

  /** Returns a command to run a SysId test, then stop the shooter. */
  private Command sysIdCommand(Command test, String name) {
    return run(
            coroutine -> {
              state = State.SYSID;
              coroutine.await(test);
              stopShooter();
            })
        .whenCanceled(this::stopShooter)
        .named(name);
  }
}
