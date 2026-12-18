/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;

/** Tests the pose and velocity holder. {@link States} is a singleton, so each test resets it. */
class StatesTest {
  private static final double EPS = 1e-6;

  private final States states = States.getInstance();

  private static SwerveModulePosition[] zeroPositions() {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
  }

  @BeforeEach
  void resetState() {
    states.resetPose(Rotation2d.ZERO, zeroPositions(), new Pose2d());
    states.setRobotVelocity(new ChassisVelocities());
  }

  @Test
  void resetPoseSetsEstimatedPose() {
    Pose2d target = new Pose2d(1.5, -2.0, Rotation2d.fromDegrees(30));

    states.resetPose(Rotation2d.ZERO, zeroPositions(), target);

    assertEquals(1.5, states.getRobotPose().getX(), EPS);
    assertEquals(-2.0, states.getRobotPose().getY(), EPS);
    assertEquals(30.0, states.getRobotRotation().getDegrees(), EPS);
  }

  @Test
  void odometryWithoutMovementKeepsPose() {
    states.resetPose(Rotation2d.ZERO, zeroPositions(), new Pose2d(3.0, 1.0, Rotation2d.ZERO));

    states.addOdometryMeasurement(1.0, Rotation2d.ZERO, zeroPositions());
    states.addOdometryMeasurement(1.01, Rotation2d.ZERO, zeroPositions());

    assertEquals(3.0, states.getRobotPose().getX(), EPS);
    assertEquals(1.0, states.getRobotPose().getY(), EPS);
  }

  @Test
  void odometryMovesPoseAlongModuleDistance() {
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(0.5, Rotation2d.ZERO);
    }

    states.addOdometryMeasurement(1.0, Rotation2d.ZERO, zeroPositions());
    states.addOdometryMeasurement(1.01, Rotation2d.ZERO, moved);

    assertEquals(0.5, states.getRobotPose().getX(), 1e-3);
    assertEquals(0.0, states.getRobotPose().getY(), 1e-3);
  }

  @Test
  void robotVelocityIsStored() {
    states.setRobotVelocity(new ChassisVelocities(1.0, 0.5, 0.25));

    assertEquals(1.0, states.getRobotVelocity().vx, EPS);
    assertEquals(0.5, states.getRobotVelocity().vy, EPS);
    assertEquals(0.25, states.getRobotVelocity().omega, EPS);
  }

  @Test
  void fieldVelocityIsRotatedByRobotHeading() {
    // Robot facing +Y (90 degrees) and driving forward: field velocity points along +Y.
    states.resetPose(Rotation2d.ZERO, zeroPositions(), new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    states.setRobotVelocity(new ChassisVelocities(2.0, 0.0, 0.0));

    assertEquals(0.0, states.getFieldVelocity().vx, 1e-6);
    assertEquals(2.0, states.getFieldVelocity().vy, 1e-6);
  }
}
