/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.drive;

import static org.wpilib.units.Units.*;

import br.com.megazord7563.States;
import static br.com.megazord7563.constants.DriveConstants.*;
import br.com.megazord7563.constants.DriveConstants.DriveSpeedMode;
import br.com.megazord7563.constants.RobotConstants;
import br.com.megazord7563.constants.RobotConstants.Mode;
import br.com.megazord7563.constants.TunerConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import br.com.megazord7563.util.JoystickUtil;
import br.com.megazord7563.util.LocalADStarAK;
import choreo.Choreo;
import choreo.trajectory.Trajectory;
import choreo.trajectory.SwerveSample;
import com.pathplanner.lib.command3.AutoBuilder;
import com.pathplanner.lib.command3.PathfindingCommand;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.UsageReporting;

/**
 * Swerve drivetrain mechanism (4 Kraken X60 modules + gyro).
 *
 * <p>
 * Responsibilities:
 *
 * <ul>
 * <li>Convert chassis velocities into per-module setpoints (kinematics,
 * discretization and wheel
 * desaturation).
 * <li>Read the sensors (gyro and modules) every cycle and process the odometry
 * samples collected
 * by the {@link PhoenixOdometryThread}.
 * <li>Feed {@link States} with odometry and measured velocity. {@code Drive}
 * does <b>not</b>
 * keep its own pose estimator: {@code RobotState} is the single source of truth
 * for the robot
 * pose.
 * <li>Configure the PathPlanner AutoBuilder and the SysId routines.
 * </ul>
 *
 * <p>
 * Pose data flow:
 *
 * <pre>
 *   modules + gyro ------(Drive.periodic)------> RobotState.addOdometryMeasurement
 *   vision --------------------------------------> RobotState.addVisionMeasurement
 *   rest of the code <---------------------------- RobotState.getRobotPose
 * </pre>
 *
 * <p>
 * Commands v3 does not call {@code periodic()} automatically, so the
 * constructor registers it
 * with the {@link Scheduler}.
 */
public class Drive implements MechanismModel {
  /**
   * Odometry frequency in Hz: 250 Hz on CAN FD, 100 Hz on CAN 2.0. TunerConstants
   * does not generate
   * this constant, so it is declared here.
   */
  static final double ODOMETRY_FREQUENCY = TunerConstants.kCANBus.isNetworkFD() ? 250.0 : 100.0;

  /**
   * Drive base radius (m): distance from the robot center to the farthest module.
   * Used to convert
   * the maximum linear speed into the maximum angular speed.
   */
  public static final double DRIVE_BASE_RADIUS = Math.max(
      Math.max(
          Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
          Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
      Math.max(
          Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
          Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  // Robot physical constants for PathPlanner
  /** Robot mass (kg). */
  private static final double ROBOT_MASS_KG = 74.088;
  /** Robot moment of inertia (kg*m^2). */
  private static final double ROBOT_MOI = 6.883;
  /** Coefficient of friction between the wheel and the carpet. */
  private static final double WHEEL_COF = 1.2;

  /**
   * Robot configuration used by PathPlanner (mass, inertia, module and module
   * positions).
   */
  private static final RobotConfig PP_CONFIG = new RobotConfig(
      ROBOT_MASS_KG,
      ROBOT_MOI,
      new ModuleConfig(
          TunerConstants.FrontLeft.WheelRadius,
          TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
          WHEEL_COF,
          DCMotor.getKrakenX60Foc(1)
              .withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio),
          TunerConstants.FrontLeft.SlipCurrent,
          1),
      getModuleTranslations());

  // Choreo trajectory feedback controllers. Gains should be tuned on the robot.
  /** X position feedback for Choreo trajectories. */
  private final PIDController choreoXController = new PIDController(5.0, 0.0, 0.0, RobotConstants.LOOP_PERIOD_SECS);
  /** Y position feedback for Choreo trajectories. */
  private final PIDController choreoYController = new PIDController(5.0, 0.0, 0.0, RobotConstants.LOOP_PERIOD_SECS);
  /** Heading feedback for Choreo trajectories. */
  private final PIDController choreoHeadingController = new PIDController(9.0, 0.0, 0.0,
      RobotConstants.LOOP_PERIOD_SECS);

  /**
   * Lock shared with the odometry thread. Ensures the reads in {@code periodic()}
   * are not
   * interrupted by new samples in the middle of a cycle.
   */
  static final Lock odometryLock = new ReentrantLock();

  /** Gyro hardware layer (real, simulated or empty during replay). */
  private final GyroIO gyroIO;
  /** Gyro inputs, logged by AdvantageKit. */
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  /** Swerve modules, in order: FL, FR, BL, BR. */
  private final Module[] modules = new Module[4];
  /** Drive characterization (SysId) routine. */
  private final SysIdRoutine sysId;
  /** Alert shown when the gyro is disconnected (outside of simulation). */
  private final Alert gyroDisconnectedAlert = new Alert(
      "Disconnected_Gyro",
      "Disconnected gyro, using kinematics as fallback.",
      Alert.Level.HIGH);

  /** Swerve kinematics, built from the module positions. */
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());

  /**
   * Robot heading from the gyro. Without a gyro, it is integrated from the
   * kinematics. It is also
   * the value sent to RobotState as the gyro reading.
   */
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;

  /** Last module positions, used to compute the delta of each sample. */
  private final SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
  };

  /** Current driver speed preset. */
  private DriveSpeedMode currentDriveSpeedMode = DriveSpeedMode.FAST;

  /**
   * Creates the drive and configures PathPlanner, Choreo, SysId and the odometry
   * thread.
   *
   * @param gyroIO     gyro IO
   * @param flModuleIO front-left module IO
   * @param frModuleIO front-right module IO
   * @param blModuleIO back-left module IO
   * @param brModuleIO back-right module IO
   */
  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    choreoHeadingController.enableContinuousInput(-Math.PI, Math.PI);

    // Usage reporting for the AdvantageKit swerve template
    UsageReporting.reportUsage("AdvantageKit/Template/TalonFXSwerve", "");

    // Start the thread that collects high-frequency odometry
    PhoenixOdometryThread.getInstance().start();

    // Configure the PathPlanner AutoBuilder. Pose and reset go through RobotState.
    AutoBuilder.configure(
        this::getPose,
        this::setPose,
        this::getChassisVelocities,
        this::runVelocity,
        new PPHolonomicDriveController(
            new PIDConstants(5.0, 0.0, 0.0), // Translation PID
            new PIDConstants(5.0, 0.0, 0.0), // Rotation PID
            RobotConstants.LOOP_PERIOD_SECS),
        PP_CONFIG,
        // Mirror paths when we are on the red alliance
        () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
        this);
    // AdvantageKit-compatible pathfinder: logs its results so pathfinding can be
    // replayed
    Pathfinding.setPathfinder(new LocalADStarAK());

    // Log the active path and the target pose from PathPlanner
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) -> {
          Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0]));
        });
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> {
          Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
        });

    // Configure SysId: the applied voltage goes straight to the drive motors
    sysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            SysIdRoutine.Config.DEFAULT_RAMP_RATE,
            SysIdRoutine.Config.DEFAULT_STEP_VOLTAGE,
            SysIdRoutine.Config.DEFAULT_TIMEOUT,
            (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
        new SysIdRoutine.SysIdMechanism(
            (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  /**
   * Periodic cycle: reads the sensors, stops the modules if the robot is disabled
   * and sends the
   * odometry samples to {@link States}.
   */
  @Override
  public void periodic() {
    // Block the odometry thread while the data is being read
    odometryLock.lock();
    try {
      gyroIO.updateInputs(gyroInputs);
      Logger.processInputs("Drive/Gyro", gyroInputs);
      for (var module : modules) {
        module.periodic();
      }
    } finally {
      odometryLock.unlock();
    }

    // WPILib's RobotState has the same simple name as ours, so it is fully
    // qualified here
    if (org.wpilib.driverstation.RobotState.isDisabled()) {
      // Stop the modules while the robot is disabled
      for (var module : modules) {
        module.stop();
      }

      // Log empty setpoints so stale values don't stay in the log
      Logger.recordOutput("SwerveModuleVelocities/Setpoints", new SwerveModuleVelocity[] {});
      Logger.recordOutput(
          "SwerveModuleVelocities/SetpointsOptimized", new SwerveModuleVelocity[] {});
    }

    // Feed odometry into RobotState (single source of truth for the pose).
    // All signals are sampled together, so module 0's timestamps apply to every
    // module.
    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read the wheel positions and compute each module's delta since the previous
      // sample
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] = new SwerveModulePosition(
            modulePositions[moduleIndex].distance - lastModulePositions[moduleIndex].distance,
            modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Update the robot heading
      if (gyroInputs.connected && gyroInputs.odometryYawPositions.length == sampleCount) {
        // Gyro connected: use the real angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // No gyro: integrate the heading from the module deltas (kinematics)
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Hand the sample to RobotState. The gyro is fed WITHOUT any alliance offset:
      // setPose()
      // resets the estimator with rawGyroRotation, so a constant offset here would
      // make the pose
      // heading jump after the first update. The alliance flip for driver control
      // belongs only in
      // the joystick drive command.
      States.getInstance()
          .addOdometryMeasurement(
              sampleTimestamps[i], rawGyroRotation, toEstimatorPositions(modulePositions));
    }

    // Publish the measured chassis velocity (robot-relative)
    States.getInstance().setRobotVelocity(getChassisVelocities());

    // Gyro disconnected alert (ignored in simulation)
    gyroDisconnectedAlert.set(!gyroInputs.connected && RobotConstants.CURRENT_MODE != Mode.SIM);
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param velocities chassis velocities (m/s and rad/s), robot-relative
   */
  public void runVelocity(ChassisVelocities velocities) {
    // Discretize to compensate for movement during one cycle (reduces drift when
    // driving and turning)
    ChassisVelocities discreteVelocities = velocities.discretize(RobotConstants.LOOP_PERIOD_SECS);
    // desaturateWheelVelocities returns a new array in 2027, so keep the result
    SwerveModuleVelocity[] setpointVelocities = SwerveDriveKinematics.desaturateWheelVelocities(
        kinematics.toSwerveModuleVelocities(discreteVelocities),
        TunerConstants.kSpeedAt12Volts);

    // Log the unoptimized setpoints
    Logger.recordOutput("SwerveModuleVelocities/Setpoints", setpointVelocities);
    Logger.recordOutput("SwerveChassisVelocities/Setpoints", discreteVelocities);

    // Send the setpoints to the modules; each module returns its optimized setpoint
    SwerveModuleVelocity[] optimizedVelocities = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      optimizedVelocities[i] = modules[i].runVelocity(setpointVelocities[i]);
    }

    // Log the optimized setpoints
    Logger.recordOutput("SwerveModuleVelocities/SetpointsOptimized", optimizedVelocities);
  }

  /**
   * Returns the command used to warm up PathPlanner path following and
   * pathfinding. Schedule it
   * once during robot init to avoid a delay on the first real path.
   */
  public Command pathPlannerWarmupCmd() {
    return PathfindingCommand.warmupCommand();
  }

  /**
   * Returns true when blue-origin Choreo trajectories must be mirrored (red
   * alliance).
   */
  private static boolean choreoMirrorForRed() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  /**
   * Returns a command that resets odometry to the starting pose of a Choreo
   * trajectory. The pose is
   * mirrored for the red alliance.
   */
  public Command choreoResetOdometry(String trajectoryName) {
    return run(coroutine -> {
      Optional<Trajectory<SwerveSample>> trajectory = Choreo.loadTrajectory(trajectoryName);
      trajectory
          .flatMap(t -> t.getInitialPose(choreoMirrorForRed()))
          .ifPresent(this::setPose);
    })
        .named("ChoreoResetOdometry_" + trajectoryName);
  }

  /**
   * Returns a command that follows the named Choreo trajectory (loaded from
   * src/main/deploy/choreo) and stops the drive afterwards. Blue-origin
   * trajectories are mirrored
   * automatically on the red alliance. The trajectory is loaded when the command
   * starts. It ends
   * when the trajectory time has elapsed, and does nothing if the file cannot be
   * loaded.
   *
   * <p>
   * This uses ChoreoLib's low-level API: the published ChoreoLib 2027 alpha only
   * ships the
   * AutoFactory/AutoRoutine classes for Commands v2, so event markers are not
   * handled here.
   */
  public Command choreoTrajectoryCmd(String trajectoryName) {
    return run(coroutine -> {
      Optional<Trajectory<SwerveSample>> loaded = Choreo.loadTrajectory(trajectoryName);
      if (loaded.isEmpty()) {
        return; // Choreo already reported the missing/invalid file
      }
      Trajectory<SwerveSample> trajectory = loaded.get();
      boolean mirror = choreoMirrorForRed();
      double startTime = Timer.getTimestamp();
      double elapsed = 0.0;
      while (elapsed <= trajectory.getTotalTime()) {
        Optional<SwerveSample> sample = trajectory.sampleAt(elapsed, mirror);
        if (sample.isEmpty()) {
          break;
        }
        followTrajectoryChoreo(sample.get());
        coroutine.yield();
        elapsed = Timer.getTimestamp() - startTime;
      }
    })
        .whenExited(this::stop)
        .named("ChoreoTrajectory_" + trajectoryName);
  }

  /**
   * Follows a Choreo swerve sample using field-relative feedforward and pose
   * feedback.
   *
   * <p>
   * Choreo samples are expressed in the field coordinate frame. The corrected
   * field-relative
   * velocities are converted to robot-relative before being passed to
   * runVelocity().
   */
  public void followTrajectoryChoreo(SwerveSample sample) {
    Pose2d currentPose = getPose();

    double vx = sample.vx + choreoXController.calculate(currentPose.getX(), sample.x);
    double vy = sample.vy + choreoYController.calculate(currentPose.getY(), sample.y);
    double omega = sample.omega
        + choreoHeadingController.calculate(
            currentPose.getRotation().getRadians(), sample.heading);

    ChassisVelocities fieldVelocities = new ChassisVelocities(vx, vy, omega);
    ChassisVelocities robotVelocities = fieldVelocities.toRobotRelative(currentPose.getRotation());

    Logger.recordOutput(
        "Choreo/DesiredPose", new Pose2d(sample.x, sample.y, new Rotation2d(sample.heading)));
    Logger.recordOutput("Choreo/CurrentPose", currentPose);
    Logger.recordOutput("Choreo/FieldRelativeVelocities", fieldVelocities);

    runVelocity(robotVelocities);
  }

  /**
   * Pathfinds to a specific pose using PathPlanner. The pose is read when the
   * command starts, not
   * when it is created. It is NOT mirrored for the red alliance, so the supplier
   * must already
   * return the correct pose in blue-origin field coordinates.
   *
   * @param poseSupplier    supplies the target pose
   * @param maxSpeed        maximum linear velocity in meters/sec
   * @param maxAcceleration maximum linear acceleration in meters/sec^2
   * @return the pathfinding command
   */
  public Command pathfindToPose(
      Supplier<Pose2d> poseSupplier, double maxSpeed, double maxAcceleration) {
    PathConstraints constraints = new PathConstraints(maxSpeed, maxAcceleration, 2 * Math.PI, 3 * Math.PI);

    // The pathfinding command needs the pose when it is built, so build it when
    // this one starts
    return run(coroutine -> coroutine.await(AutoBuilder.pathfindToPose(poseSupplier.get(), constraints, 0.0)))
        .named("PathfindToPose");
  }

  /**
   * Pathfinds to the start of a PathPlanner path file, then follows it. The robot
   * configuration was
   * already given to AutoBuilder in the constructor, so it is not reloaded here.
   *
   * @param pathName path file name, without extension
   * @return the path command, or a no-op command if the file cannot be loaded
   */
  public Command pathfindThenFollow(String pathName) {
    try {
      PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
      PathConstraints constraints = new PathConstraints(1.0, 1.0, Math.PI, Math.PI);

      return AutoBuilder.pathfindThenFollowPath(path, constraints);
    } catch (Exception e) {
      DriverStationErrors.reportError(
          "Failed to load PathPlanner path '" + pathName + "': " + e.getMessage(),
          e.getStackTrace());
      return Command.noRequirements(coroutine -> {
      }).named("PathfindThenFollow_NoPath");
    }
  }

  /**
   * Follows a PathPlanner path file.
   *
   * @param pathName path file name, without extension
   * @return the path command, or a no-op command if the file cannot be loaded
   */
  public Command followPath(String pathName) {
    try {
      PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);

      return AutoBuilder.followPath(path);
    } catch (Exception e) {
      DriverStationErrors.reportError(
          "Failed to load PathPlanner path '" + pathName + "': " + e.getMessage(),
          e.getStackTrace());
      return Command.noRequirements(coroutine -> {
      }).named("FollowPath_NoPath");
    }
  }

  /**
   * Ends the current path: cancels the commands using the drive, removes any
   * PathPlanner feedback
   * overrides and stops the robot.
   */
  public void endPath() {
    for (Command command : getRunningCommands()) {
      getRegisteredScheduler().cancel(command);
    }
    PPHolonomicDriveController.clearFeedbackOverrides();
    stop();
  }

  /**
   * Runs the drive in a straight line with the specified characterization output
   * (used by SysId and
   * other characterization routines).
   *
   * @param output output applied to the drive motors (voltage in volts)
   */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisVelocities());
  }

  /**
   * Stops the drive and turns the modules into an "X" arrangement to resist being
   * pushed. The
   * modules return to their normal orientation the next time a nonzero velocity
   * is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle().orElse(Rotation2d.ZERO);
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /**
   * Returns a command that runs the SysId quasistatic test.
   *
   * @param direction test direction
   */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(coroutine -> {
      runCharacterization(0.0); // Zero the output before starting
      coroutine.wait(Seconds.of(1.0)); // Let the modules settle
      coroutine.await(sysId.quasistatic(direction));
    })
        .named("SysIdQuasistatic_" + direction);
  }

  /**
   * Returns a command that runs the SysId dynamic test.
   *
   * @param direction test direction
   */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(coroutine -> {
      runCharacterization(0.0); // Zero the output before starting
      coroutine.wait(Seconds.of(1.0)); // Let the modules settle
      coroutine.await(sysId.dynamic(direction));
    })
        .named("SysIdDynamic_" + direction);
  }

  /** Returns the measured module velocities (turn angle and drive velocity). */
  @AutoLogOutput(key = "SwerveModuleVelocities/Measured")
  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      velocities[i] = modules[i].getVelocity();
    }
    return velocities;
  }

  /** Returns the measured module positions (turn angle and distance traveled). */
  public SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  /** Returns the measured chassis velocity, robot-relative. */
  @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
  public ChassisVelocities getChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleVelocities());
  }

  /**
   * Returns the position of each wheel in radians (used for wheel radius
   * characterization).
   */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /**
   * Returns the average module velocity in rotations/sec (Phoenix native units),
   * used for
   * feedforward characterization.
   */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current estimated pose (from RobotState). */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return States.getInstance().getRobotPose();
  }

  /** Returns the current estimated rotation (from RobotState). */
  public Rotation2d getRotation() {
    return States.getInstance().getRobotRotation();
  }

  /**
   * Resets the robot pose. Drive supplies the gyro and module readings that
   * RobotState needs to
   * reset the estimator.
   *
   * @param pose new pose, in field coordinates
   */
  public void setPose(Pose2d pose) {
    choreoXController.reset();
    choreoYController.reset();
    choreoHeadingController.reset();
    // Must use the same transformation as the odometry updates, otherwise the first
    // update after a
    // reset would see a huge wheel-distance jump.
    States.getInstance()
        .resetPose(rawGyroRotation, toEstimatorPositions(getModulePositions()), pose);
  }

  /** Returns the raw gyro rotation (without any alliance offset). */
  public Rotation2d getRawGyroRotation() {
    return rawGyroRotation;
  }

  /**
   * Module positions as the pose estimator must see them. With
   * ODOMETRY_INVERT_TRANSLATION the
   * wheel distance sign is flipped (same result as turning each module 180
   * degrees), which mirrors
   * the estimated translation while leaving the gyro heading alone.
   */
  private static SwerveModulePosition[] toEstimatorPositions(SwerveModulePosition[] positions) {
    if (!ODOMETRY_INVERT_TRANSLATION) {
      return positions;
    }
    SwerveModulePosition[] inverted = new SwerveModulePosition[positions.length];
    for (int i = 0; i < positions.length; i++) {
      inverted[i] = new SwerveModulePosition(-positions[i].distance, positions[i].angle);
    }
    return inverted;
  }

  /**
   * Adds a timestamped vision measurement. This only forwards to RobotState;
   * ideally vision should
   * call RobotState directly.
   *
   * @param visionRobotPoseMeters    robot pose measured by vision
   * @param timestampSeconds         capture time (s)
   * @param visionMeasurementStdDevs measurement standard deviations (x, y, theta)
   */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    States.getInstance()
        .addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in m/s (at 12 V). */
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in rad/s. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  /**
   * Returns the position of each module relative to the robot center, in order
   * FL, FR, BL, BR. It is
   * static because RobotState and the PathPlanner constants need it before a
   * Drive instance exists.
   */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
        new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
        new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
        new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
        new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }

  /** Returns the current driver speed preset. */
  @AutoLogOutput(key = "DriveSpeedMode")
  public DriveSpeedMode getCurrentDriveSpeedMode() {
    return currentDriveSpeedMode;
  }

  /**
   * Sets the driver speed preset.
   *
   * @param currentDriveSpeedMode the new preset
   * @return the preset that was set
   */
  public DriveSpeedMode setCurrentDriveSpeedMode(DriveSpeedMode currentDriveSpeedMode) {
    this.currentDriveSpeedMode = currentDriveSpeedMode;
    return currentDriveSpeedMode;
  }

  /**
   * Creates a command that drives the robot using joystick inputs.
   *
   * <p>
   * Converts joystick inputs into field-relative chassis velocities,
   * applying input shaping, rotation sensitivity, and the current drive speed
   * mode.
   * The driver perspective is automatically adjusted based on the robot's
   * alliance.
   *
   * @param xSupplier     supplies the forward/backward joystick input
   * @param ySupplier     supplies the left/right joystick input
   * @param omegaSupplier supplies the rotational joystick input
   * @param leftStick     supplies whether the left stick button is pressed,
   *                      adjusting the rotation sensitivity
   * @return a continuously running command that controls the drive
   */
  public Command joystickDrive(
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier leftStick) {

    return runRepeatedly(
        () -> {
          // Apply cubic input shaping to the translation axes.
          Translation2d linearVelocity = JoystickUtil.getLinearVelocityFromJoysticks(
              Math.pow(xSupplier.getAsDouble(), 3),
              Math.pow(ySupplier.getAsDouble(), 3));

          // Apply cubic input shaping to the rotation axis.
          double omega = Math.pow(omegaSupplier.getAsDouble(), 3);

          // Adjust rotational sensitivity based on the left stick button.
          double omegaMultiplier = leftStick.getAsBoolean() ? 0.6 : 0.8;
          omega *= omegaMultiplier;

          // Scale the requested velocities according to the current drive speed mode.
          double speedMultiplier = getCurrentDriveSpeedMode().getSpeedMultiplier();

          ChassisVelocities speeds = new ChassisVelocities(
              linearVelocity.getX()
                  * getMaxLinearSpeedMetersPerSec()
                  * speedMultiplier,
              linearVelocity.getY()
                  * getMaxLinearSpeedMetersPerSec()
                  * speedMultiplier,
              omega * getMaxAngularSpeedRadPerSec());

          // Reverse the driver perspective when the robot is on the red alliance.
          boolean isRedAlliance = MatchState.getAlliance()
              .filter(alliance -> alliance == Alliance.RED)
              .isPresent();

          // Calculate the driver-relative orientation for field-relative driving.
          Rotation2d driverRotation = isRedAlliance
              ? getRotation().plus(Rotation2d.fromRadians(Math.PI))
              : getRotation();

          // Convert the requested velocities to field-relative speeds and apply them.
          runVelocity(speeds.toFieldRelative(driverRotation));
        })
        .named("Joystick Drive");
  }

  /**
   * Creates a command that drives the robot using joystick translation inputs
   * while maintaining a target heading through a profiled PID controller.
   *
   * <p>
   * Translation is controlled directly by the joystick, while angular velocity
   * is automatically calculated to reach and maintain the desired heading.
   * The heading controller uses continuous input to handle angular wraparound,
   * ensuring that the robot always takes the shortest rotational path.
   *
   * <p>
   * The driver perspective is automatically adjusted according to the current
   * alliance, allowing consistent field-relative controls regardless of alliance.
   *
   * @param xSupplier        supplies the forward/backward joystick input
   * @param ySupplier        supplies the left/right joystick input
   * @param rotationSupplier supplies the desired robot heading
   * @return a continuously running command that controls the drive
   */
  public Command joystickDriveAtAngle(
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier) {

    // Create a profiled PID controller to regulate the robot's heading.
    // Motion constraints limit the maximum angular velocity and acceleration,
    // producing smoother rotational movements.
    ProfiledPIDController angleController = new ProfiledPIDController(
        ANGLE_KP,
        0.0,
        ANGLE_KD,
        new TrapezoidProfile.Constraints(
            ANGLE_MAX_VELOCITY,
            ANGLE_MAX_ACCELERATION),
        RobotConstants.LOOP_PERIOD_SECS);

    // Enable continuous input to handle the angular boundary at +/- PI radians.
    // This ensures that the controller always chooses the shortest rotational path.
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Track whether the controller has been initialized for the current execution.
    // The array allows its value to be modified inside the lambda expression.
    boolean[] initialized = { false };

    return runRepeatedly(
        () -> {

          // Reset the controller using the current robot heading when the
          // command starts, preventing previous controller state from affecting
          // the initial rotational response.
          if (!initialized[0]) {
            angleController.reset(getRotation().getRadians());
            initialized[0] = true;
          }

          // Convert joystick inputs into a normalized translation vector.
          Translation2d linearVelocity = JoystickUtil.getLinearVelocityFromJoysticks(
              xSupplier.getAsDouble(),
              ySupplier.getAsDouble());

          // Calculate the required angular velocity to reach the desired heading.
          // The current robot heading is used as the measurement, while the
          // supplied rotation represents the target heading.
          double omega = angleController.calculate(
              getRotation().getRadians(),
              rotationSupplier.get().getRadians());

          // Scale translation according to the maximum linear speed and
          // the currently selected drive speed mode.
          double speedMultiplier = getMaxLinearSpeedMetersPerSec()
              * getCurrentDriveSpeedMode().getSpeedMultiplier();

          // Combine the scaled translation velocities with the PID-generated
          // angular velocity into a chassis velocity request.
          ChassisVelocities speeds = new ChassisVelocities(
              linearVelocity.getX() * speedMultiplier,
              linearVelocity.getY() * speedMultiplier,
              omega);

          // Reverse the driver perspective when the robot is on the red alliance.
          // This keeps joystick directions consistent from the driver's perspective.
          boolean isRedAlliance = MatchState.getAlliance()
              .filter(alliance -> alliance == Alliance.RED)
              .isPresent();

          // Calculate the driver-relative orientation used for field-relative driving.
          // A 180-degree rotation is applied for the red alliance.
          Rotation2d driverRotation = isRedAlliance
              ? getRotation().plus(Rotation2d.fromRadians(Math.PI))
              : getRotation();

          // Convert the requested chassis velocities into field-relative
          // velocities and send them to the drivetrain.
          runVelocity(speeds.toFieldRelative(driverRotation));
        })
        .named("Joystick Drive At Angle");
  }

  /**
   * Measures the velocity feedforward constants (kS and kV) of the drive motors.
   *
   * <p>
   * The command progressively increases the applied voltage while collecting
   * velocity samples. Once interrupted, linear regression is used to calculate
   * the feedforward constants.
   *
   * <p>
   * This command should only be used when the drivetrain is configured
   * for voltage control.
   *
   * @return a command that characterizes the drivetrain feedforward constants
   */
  public Command feedforwardCharacterization() {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return run(
        coro -> {
          // Clear previously collected characterization data.
          velocitySamples.clear();
          voltageSamples.clear();

          // Keep the modules stationary while they orient.
          runCharacterization(0.0);

          // Allow the modules to fully orient before starting the voltage ramp.
          coro.wait(Seconds.of(FF_START_DELAY));

          // Start the characterization timer.
          timer.restart();

          // Continuously increase the applied voltage and collect measurements.
          while (true) {
            // Calculate the requested voltage based on elapsed time.
            double voltage = timer.get() * FF_RAMP_RATE;

            // Apply the characterization voltage.
            runCharacterization(voltage);

            // Record the corresponding velocity and voltage measurements.
            velocitySamples.add(getFFCharacterizationVelocity());
            voltageSamples.add(voltage);

            // Allow other commands and scheduler tasks to execute.
            coro.yield();
          }
        })
        // Calculate and print the results when the command exits.
        .whenExited(
            () -> {
              int n = velocitySamples.size();

              // Accumulate the values required for linear regression.
              double sumX = 0.0;
              double sumY = 0.0;
              double sumXY = 0.0;
              double sumX2 = 0.0;

              for (int i = 0; i < n; i++) {
                double velocity = velocitySamples.get(i);
                double voltage = voltageSamples.get(i);

                sumX += velocity;
                sumY += voltage;
                sumXY += velocity * voltage;
                sumX2 += velocity * velocity;
              }

              // Calculate the regression denominator.
              double denominator = n * sumX2 - sumX * sumX;

              // Ensure that enough valid measurements were collected.
              if (n < 2 || Math.abs(denominator) < 1e-9) {
                System.out.println(
                    "Insufficient data for drive feedforward characterization.");
                return;
              }

              // Calculate the static and velocity feedforward constants.
              double kS = (sumY * sumX2 - sumX * sumXY) / denominator;
              double kV = (n * sumXY - sumX * sumY) / denominator;

              // Format and print the characterization results.
              NumberFormat formatter = new DecimalFormat("#0.00000");

              System.out.println(
                  "********** Drive FF Characterization Results **********");
              System.out.println("\tkS: " + formatter.format(kS));
              System.out.println("\tkV: " + formatter.format(kV));
            })
        .named("Feedforward Characterization");
  }

  /**
   * Measures the effective wheel radius by rotating the robot in place.
   *
   * <p>
   * The drivetrain progressively increases its angular velocity while wheel
   * encoder positions and gyro rotation are monitored. The effective wheel
   * radius is calculated using the accumulated angular displacement and
   * average wheel displacement.
   *
   * @return a command that characterizes the effective wheel radius
   */
  public Command wheelRadiusCharacterization() {
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return run(
        coro -> {
          SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);

          Timer timer = new Timer();

          // Reset the acceleration limiter and start the measurement timer.
          limiter.reset(0.0);
          timer.restart();

          boolean measurementStarted = false;

          // Continuously rotate the robot and collect characterization data.
          while (true) {
            // Gradually increase the requested angular velocity.
            double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);

            // Rotate the robot in place.
            runVelocity(
                new ChassisVelocities(0.0, 0.0, speed));

            // Wait for the modules to fully orient before recording measurements.
            if (!measurementStarted && timer.get() >= 1.0) {
              // Record the initial wheel positions and gyro heading.
              state.positions = getWheelRadiusCharacterizationPositions();

              state.lastAngle = getRotation();
              state.gyroDelta = 0.0;

              measurementStarted = true;
            } else if (measurementStarted) {
              // Read the current robot heading.
              Rotation2d rotation = getRotation();

              // Accumulate the absolute angular displacement.
              state.gyroDelta += Math.abs(
                  rotation.minus(state.lastAngle).getRadians());

              // Update the previous heading.
              state.lastAngle = rotation;
            }

            // Allow other commands and scheduler tasks to execute.
            coro.yield();
          }
        })
        .whenExited(
            () -> {
              // Read the final wheel encoder positions.
              double[] positions = getWheelRadiusCharacterizationPositions();

              double wheelDelta = 0.0;

              // Calculate the average absolute wheel displacement.
              for (int i = 0; i < 4; i++) {
                wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
              }

              // Ensure that valid measurements were collected.
              if (wheelDelta < 1e-9) {
                System.out.println(
                    "Insufficient data for wheel radius characterization.");
                return;
              }

              // Calculate the effective wheel radius.
              double wheelRadius = (state.gyroDelta * DRIVE_BASE_RADIUS)
                  / wheelDelta;

              // Format and print the characterization results.
              NumberFormat formatter = new DecimalFormat("#0.000");

              System.out.println(
                  "********** Wheel Radius Characterization Results **********");
              System.out.println(
                  "\tWheel Delta: "
                      + formatter.format(wheelDelta)
                      + " radians");
              System.out.println(
                  "\tGyro Delta: "
                      + formatter.format(state.gyroDelta)
                      + " radians");
              System.out.println(
                  "\tWheel Radius: "
                      + formatter.format(wheelRadius)
                      + " meters, "
                      + formatter.format(Units.metersToInches(wheelRadius))
                      + " inches");
            })
        .named("Wheel Radius Characterization");
  }

  /**
   * Stores the measurements collected during wheel radius characterization.
   */
  private static class WheelRadiusCharacterizationState {
    /** Initial wheel encoder positions. */
    double[] positions = new double[4];

    /** Robot heading recorded during the previous measurement cycle. */
    Rotation2d lastAngle = Rotation2d.ZERO;

    /** Accumulated absolute gyro angular displacement in radians. */
    double gyroDelta = 0.0;
  }

  /**
   * Creates a command that resets the drivetrain odometry to the specified pose.
   *
   * @param pose the new robot pose
   * @return a command that resets the drivetrain odometry
   */
  public Command resetOdometry(Pose2d pose) {
    return run(
        coroutine -> {
          setPose(pose);
        })
        .named("Reset Odometry to " + pose.toString());
  }

  /**
   * Creates a command that resets the drivetrain odometry to the origin.
   *
   * @return a command that resets the drivetrain odometry to the origin
   */
  public Command resetOdometry() {
    return resetOdometry(Pose2d.ZERO);
  }
}