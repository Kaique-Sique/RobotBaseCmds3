/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import br.com.megazord7563.constants.DriveConstants;
import br.com.megazord7563.mechanisms.drive.Drive;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * Single source of truth for the robot pose and velocity. The drive subsystem feeds odometry
 * samples, vision feeds measurements, and everything else reads from here.
 *
 * <p>Must not depend on RobotSystems: Drive uses this class while RobotSystems is still being
 * constructed.
 */
public class RobotState {
  private static RobotState instance;

  private final SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(
          new SwerveDriveKinematics(Drive.getModuleTranslations()),
          Rotation2d.ZERO,
          new SwerveModulePosition[] {
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
          },
          Pose2d.ZERO,
          VecBuilder.fill(
              DriveConstants.ODOMETRY_XY_STD_METERS,
              DriveConstants.ODOMETRY_XY_STD_METERS,
              DriveConstants.ODOMETRY_THETA_STD_RAD),
          // Replaced on every call to addVisionMeasurement(), only used as a fallback
          VecBuilder.fill(0.5, 0.5, 0.5));

  private ChassisVelocities robotVelocity = new ChassisVelocities();

  // Latest odometry sample, kept only for logging
  private double lastOdometryTimestamp = 0.0;
  private Rotation2d lastGyroRotation = Rotation2d.ZERO;
  private SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {};
  private int visionMeasurementCount = 0;

  private RobotState() {}

  public static RobotState getInstance() {
    if (instance == null) {
      instance = new RobotState();
    }
    return instance;
  }

  // -- Inputs ------------------------------------------------------------------

  /** Adds one timestamped odometry sample. Called by Drive. */
  public void addOdometryMeasurement(
      double timestampSeconds, Rotation2d gyroRotation, SwerveModulePosition[] modulePositions) {
    lastOdometryTimestamp = timestampSeconds;
    lastGyroRotation = gyroRotation;
    lastModulePositions = modulePositions;
    poseEstimator.updateWithTime(timestampSeconds, gyroRotation, modulePositions);
  }

  /** Adds a timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);

    visionMeasurementCount++;
    Logger.recordOutput("RobotState/Vision/Pose", visionRobotPoseMeters);
    Logger.recordOutput("RobotState/Vision/TimestampSeconds", timestampSeconds);
    Logger.recordOutput(
        "RobotState/Vision/StdDevs",
        new double[] {
          visionMeasurementStdDevs.get(0, 0),
          visionMeasurementStdDevs.get(1, 0),
          visionMeasurementStdDevs.get(2, 0)
        });
    Logger.recordOutput("RobotState/Vision/MeasurementCount", visionMeasurementCount);
  }

  /** Sets the measured robot-relative velocity. Called by Drive. */
  public void setRobotVelocity(ChassisVelocities velocity) {
    robotVelocity = velocity;
  }

  /** Resets the pose estimate. Use Drive.setPose(), which supplies the sensor readings. */
  public void resetPose(
      Rotation2d gyroRotation, SwerveModulePosition[] modulePositions, Pose2d pose) {
    poseEstimator.resetPosition(gyroRotation, modulePositions, pose);
    Logger.recordOutput("RobotState/LastResetPose", pose);
  }

  // -- Getters -----------------------------------------------------------------

  /** Returns the current estimated robot pose in field coordinates. */
  public Pose2d getRobotPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current estimated robot rotation in field coordinates. */
  public Rotation2d getRobotRotation() {
    return getRobotPose().getRotation();
  }

  /** Returns the current estimated robot-relative velocity. */
  public ChassisVelocities getRobotVelocity() {
    return robotVelocity;
  }

  /** Returns the current estimated field-relative velocity. */
  public ChassisVelocities getFieldVelocity() {
    return robotVelocity.toFieldRelative(getRobotRotation());
  }

  // -- Logging -----------------------------------------------------------------

  /** Records the current robot state. Call once per loop from the main robot loop. */
  public void log() {
    Logger.recordOutput("RobotState/Pose", getRobotPose());
    Logger.recordOutput("RobotState/Rotation", getRobotRotation());
    Logger.recordOutput("RobotState/RobotVelocity", getRobotVelocity());
    Logger.recordOutput("RobotState/FieldVelocity", getFieldVelocity());

    Logger.recordOutput("RobotState/Odometry/TimestampSeconds", lastOdometryTimestamp);
    Logger.recordOutput("RobotState/Odometry/GyroRotation", lastGyroRotation);
    Logger.recordOutput("RobotState/Odometry/ModulePositions", lastModulePositions);
  }
}