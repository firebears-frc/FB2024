// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.subsystems.drive;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

public class DriveConstants {
  public static final double maxSpeedMetersPerSec = 5.75;
  public static final double odometryFrequency = 200.0; // Hz
  public static final double trackWidth = UnitConversions.inchesToMeters(22 - 1.75 * 2);
  public static final double wheelBase = UnitConversions.inchesToMeters(28 - 1.75 * 2);
  public static final double driveBaseRadius = Math.hypot(trackWidth / 2.0, wheelBase / 2.0);
  public static final double maxAngularSpeedRadPerSec = maxSpeedMetersPerSec / driveBaseRadius;
  public static final Translation2d[] moduleTranslations =
      new Translation2d[] {
        new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
        new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
        new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
        new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)
      };

  // Zeroed rotation values for each module, see setup instructions
  public static final Rotation2d frontLeftZeroRotation = Rotation2d.fromDegrees(-90.0);
  public static final Rotation2d frontRightZeroRotation = Rotation2d.fromDegrees(0.0);
  public static final Rotation2d backLeftZeroRotation = Rotation2d.fromDegrees(180.0);
  public static final Rotation2d backRightZeroRotation = Rotation2d.fromDegrees(90.0);

  // Device CAN configuration
  public static final CANPort gyroCanBus = CANPort.CAN_S2;
  public static final int gyroCanId = 9;

  public static final CANPort frontLeftCanBus = CANPort.CAN_S2;
  public static final int frontLeftDriveCanId = 1;
  public static final int frontLeftTurnCanId = 2;

  public static final CANPort frontRightCanBus = CANPort.CAN_S2;
  public static final int frontRightDriveCanId = 3;
  public static final int frontRightTurnCanId = 4;

  public static final CANPort backLeftCanBus = CANPort.CAN_S2;
  public static final int backLeftDriveCanId = 5;
  public static final int backLeftTurnCanId = 6;

  public static final CANPort backRightCanBus = CANPort.CAN_S2;
  public static final int backRightDriveCanId = 7;
  public static final int backRightTurnCanId = 8;

  // Drive motor configuration
  public static final int driveMotorCurrentLimit = 50;
  public static final double wheelRadiusMeters = UnitConversions.inchesToMeters(1.5);
  public static final double driveMotorReduction =
      (45.0 * 20.0) / (16.0 * 15.0); // MAXSwerve with 16 pinion teeth and 20 spur teeth (High)
  public static final DCMotor driveGearbox = DCMotor.getNeoVortex(1);

  // Drive PID configuration
  // kP was tuned in 2024 as 0.25 duty cycle per m/s, converted to duty cycle per motor RPM
  public static final double driveKp =
      0.25 * (2 * Math.PI * wheelRadiusMeters) / (60.0 * driveMotorReduction);
  public static final double driveKd = 0.0;
  // kS and kV were characterized on FB2026, with kV scaled from its 4.71:1 reduction to 3.75:1.
  // Replace with values characterized on this robot.
  public static final double driveKs = 0.25;
  public static final double driveKv = 0.0621;
  public static final double driveSimP = 0.05;
  public static final double driveSimD = 0.0;
  public static final double driveSimKs = 0.0;
  public static final double driveSimKv = 0.0789;

  // Turn motor configuration
  public static final boolean turnInverted = false;
  public static final boolean turnEncoderInverted = true;
  public static final int turnMotorCurrentLimit = 20;
  public static final double turnMotorReduction = 9424.0 / 203.0;
  public static final double turnEncoderReduction = 1.0;
  public static final DCMotor turnGearbox = DCMotor.getNeo550(1);

  // Turn PID configuration
  // AdvantageKit default, in duty cycle per rotation. About the same as the 2.0 per radian used in
  // 2025 and 2026.
  public static final double turnKp = 12.0;
  public static final double turnKd = 0.0;
  public static final double turnSimP = 8.0;
  public static final double turnSimD = 0.0;

  // PathPlanner configuration
  public static final double robotMassKg = 74.088;
  public static final double robotMOI = 6.883;
  public static final double wheelCOF = 1.2;
}
