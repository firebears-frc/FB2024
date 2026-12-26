package first.robot.subsystems.arm;

import first.robot.Constants;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.Units;

public class Arm implements Mechanism {
  private static enum State {
    STARTUP,
    INTAKE,
    SPEAKER,
    AMP,
    STOW,
    SYSID
  }

  private final TunableDouble intakeInput = Tunables.addDouble("Arm/Intake Angle", 0.0);
  private final TunableDouble ampInput = Tunables.addDouble("Arm/Amp Angle", 90.0);
  private final TunableDouble stowInput = Tunables.addDouble("Arm/Stow Angle", 45.0);

  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
  private final ArmFeedforward ffModel;
  private final Debouncer debouncer = new Debouncer(0.2);
  private final Supplier<Rotation2d> angleSupplier;
  private final SysIdRoutine sysId;

  @AutoLogOutput(key = "Arm/State")
  private State state = State.STARTUP;

  @AutoLogOutput(key = "Arm/Setpoint")
  private Rotation2d setpoint;

  /** Creates a new Arm. */
  public Arm(ArmIO io, Supplier<Rotation2d> angleSupplier) {
    this.io = io;
    this.angleSupplier = angleSupplier;

    // Switch constants based on mode (the physics simulator is treated as a
    // separate robot with different tuning)
    switch (Constants.currentMode) {
      case REAL:
      case REPLAY:
        ffModel = new ArmFeedforward(0.1, 0.35, 3.74, 0.02);
        io.configurePID(7.2, 0.0, 0.0);
        break;
      case SIM:
        ffModel = new ArmFeedforward(0.0, 0.35, 3.74, 0.02);
        io.configurePID(25.0, 0.0, 0.0);
        break;
      default:
        ffModel = new ArmFeedforward(0.0, 0.0, 0.0);
        break;
    }

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                SysIdRoutine.Config.DEFAULT_RAMP_RATE,
                SysIdRoutine.Config.DEFAULT_STEP_VOLTAGE,
                SysIdRoutine.Config.DEFAULT_TIMEOUT,
                state -> Logger.recordOutput("Arm/SysIdState", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                voltage -> runVolts(voltage.in(Units.Volts)), null, this));

    // Register periodic method with scheduler
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);

    switch (state) {
      case STARTUP:
        // On init, set the setpoint to the current position
        if (setpoint == null) setAngle(inputs.position);
        break;
      case INTAKE:
        setAngle(Rotation2d.fromDegrees(intakeInput.get()));
        break;
      case SPEAKER:
        setAngle(angleSupplier.get());
        break;
      case AMP:
        setAngle(Rotation2d.fromDegrees(ampInput.get()));
        break;
      case STOW:
        setAngle(Rotation2d.fromDegrees(stowInput.get()));
        break;
      case SYSID:
        // The SysId command controls the voltage directly, don't run closed loop
        return;
    }

    double ffVolts = ffModel.calculate(inputs.position.getRadians(), 0.0);
    Logger.recordOutput("Arm/ffVolts", ffVolts);
    io.setPosition(setpoint, ffVolts);
  }

  @AutoLogOutput(key = "Arm/Error")
  private Rotation2d getError() {
    // The setpoint is null until the first periodic update
    return setpoint == null ? Rotation2d.ZERO : inputs.position.minus(setpoint);
  }

  @AutoLogOutput(key = "Arm/AtPosition")
  private boolean atPosition() {
    return setpoint != null && Math.abs(getError().getDegrees()) < 1.0;
  }

  @AutoLogOutput(key = "Arm/OnTarget")
  private boolean onTarget() {
    return debouncer.calculate(atPosition());
  }

  /** Run open loop at the specified voltage. */
  private void runVolts(double volts) {
    io.setVoltage(volts);
  }

  private void setAngle(Rotation2d angle) {
    if (angle.getDegrees() > ArmConstants.MAXIMUM.getDegrees()) setpoint = ArmConstants.MAXIMUM;
    else if (angle.getDegrees() < ArmConstants.MINIMUM.getDegrees())
      setpoint = ArmConstants.MINIMUM;
    else setpoint = angle;
  }

  /** Returns a command to move the arm to the specified state, ending once it is on target. */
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

  /** Returns a command to move the arm to intake state. */
  public Command intake() {
    return stateCommand(State.INTAKE, "ArmIntake");
  }

  /** Returns a command to move the arm to speaker state. */
  public Command speaker() {
    return stateCommand(State.SPEAKER, "ArmSpeaker");
  }

  /** Returns a command to move the arm to amp state. */
  public Command amp() {
    return stateCommand(State.AMP, "ArmAmp");
  }

  /** Returns a command to move the arm to stow state. */
  public Command stow() {
    return stateCommand(State.STOW, "ArmStow");
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysIdCommand(
        sysId.quasistatic(direction),
        "ArmSysIdQuasistatic"
            + (direction == SysIdRoutine.Direction.FORWARD ? "Forward" : "Reverse"));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysIdCommand(
        sysId.dynamic(direction),
        "ArmSysIdDynamic" + (direction == SysIdRoutine.Direction.FORWARD ? "Forward" : "Reverse"));
  }

  /** Returns a command to run a SysId test, then move the arm to amp state. */
  private Command sysIdCommand(Command test, String name) {
    Command amp = amp();
    return run(
            coroutine -> {
              state = State.SYSID;
              coroutine.await(test);
              coroutine.await(amp);
            })
        .whenCanceled(this::holdAfterSysId)
        .named(name);
  }

  /** Resumes closed loop control at the current position if a SysId test was interrupted. */
  private void holdAfterSysId() {
    if (state == State.SYSID) {
      setAngle(inputs.position);
      state = State.STARTUP;
    }
  }
}
