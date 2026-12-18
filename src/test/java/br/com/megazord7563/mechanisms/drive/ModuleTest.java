/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import br.com.megazord7563.constants.TunerConstants;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** Tests {@link Module} against a fake {@link ModuleIO}, without hardware. */
class ModuleTest {
  private static final double EPS = 1e-6;
  private static final double WHEEL_RADIUS = TunerConstants.FrontLeft.WheelRadius;

  /** Fake IO: replays configurable inputs and remembers the last outputs. */
  private static final class FakeModuleIO implements ModuleIO {
    double[] timestamps = new double[] {};
    double[] drivePositionsRad = new double[] {};
    Rotation2d[] turnPositions = new Rotation2d[] {};
    Rotation2d turnPosition = Rotation2d.ZERO;

    double driveVelocityRadPerSec = Double.NaN;
    double driveOpenLoop = Double.NaN;
    double turnOpenLoop = Double.NaN;
    Rotation2d turnSetpoint = null;

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
      inputs.driveConnected = true;
      inputs.turnConnected = true;
      inputs.turnEncoderConnected = true;
      inputs.turnPosition = turnPosition;
      inputs.odometryTimestamps = timestamps;
      inputs.odometryDrivePositionsRad = drivePositionsRad;
      inputs.odometryTurnPositions = turnPositions;
    }

    @Override
    public void setDriveOpenLoop(double output) {
      driveOpenLoop = output;
    }

    @Override
    public void setTurnOpenLoop(double output) {
      turnOpenLoop = output;
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {
      driveVelocityRadPerSec = velocityRadPerSec;
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
      turnSetpoint = rotation;
    }
  }

  /**
   * WPILib throws if two alerts share an id, and Module builds its alert ids from its index. Each
   * test therefore needs a Module with an index never used before in this JVM.
   */
  private static final AtomicInteger NEXT_MODULE_INDEX = new AtomicInteger(100);

  private FakeModuleIO io;
  private Module module;

  @BeforeEach
  void setUp() {
    io = new FakeModuleIO();
    module = new Module(io, NEXT_MODULE_INDEX.getAndIncrement(), TunerConstants.FrontLeft);
  }

  @Test
  void periodicConvertsOdometrySamplesToMeters() {
    io.timestamps = new double[] {1.00, 1.01};
    io.drivePositionsRad = new double[] {2.0, 4.0};
    io.turnPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.fromDegrees(10)};

    module.periodic();

    SwerveModulePosition[] positions = module.getOdometryPositions();
    assertEquals(2, positions.length);
    assertEquals(2.0 * WHEEL_RADIUS, positions[0].distance, EPS);
    assertEquals(4.0 * WHEEL_RADIUS, positions[1].distance, EPS);
    assertEquals(10.0, positions[1].angle.getDegrees(), EPS);
    assertEquals(2, module.getOdometryTimestamps().length);
  }

  @Test
  void runVelocitySendsWheelRadiansPerSecond() {
    module.periodic();

    SwerveModuleVelocity optimized =
        module.runVelocity(new SwerveModuleVelocity(2.0, Rotation2d.ZERO));

    assertEquals(2.0 / WHEEL_RADIUS, io.driveVelocityRadPerSec, EPS);
    assertEquals(0.0, io.turnSetpoint.getDegrees(), EPS);
    assertEquals(2.0, optimized.velocity, EPS);
  }

  @Test
  void runVelocityReversesInsteadOfTurning180Degrees() {
    module.periodic(); // module is facing 0 degrees

    SwerveModuleVelocity optimized =
        module.runVelocity(new SwerveModuleVelocity(1.0, Rotation2d.fromDegrees(180)));

    assertEquals(-1.0, optimized.velocity, EPS);
    assertEquals(0.0, Math.abs(optimized.angle.getDegrees()), EPS);
  }

  @Test
  void stopZeroesBothMotors() {
    module.stop();

    assertEquals(0.0, io.driveOpenLoop, EPS);
    assertEquals(0.0, io.turnOpenLoop, EPS);
  }
}