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
import java.util.Comparator;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.Optional;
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
   * Cache of already loaded Choreo trajectories (blue-origin). Mirroring for the
   * red alliance is
   * applied when sampling, so a single cache entry serves both alliances. A
   * missing/invalid file is
   * cached as {@link Optional#empty()}.
   */
  private final Map<String, Optional<Trajectory<SwerveSample>>> choreoCache = new HashMap<>();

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
   * Loads a Choreo trajectory from disk only the first time it is requested;
   * afterwards it comes
   * from the cache. A missing/invalid file is cached as empty (Choreo already
   * reports the error).
   */
  private Optional<Trajectory<SwerveSample>> loadChoreo(String name) {
    return choreoCache.computeIfAbsent(name, Choreo::loadTrajectory);
  }

  /**
   * Loads Choreo trajectories ahead of the match so no JSON parsing happens in
   * the middle of the
   * autonomous period. Call it outside the control loop (robot constructor or the
   * autonomous
   * OpMode constructor), e.g. {@code drive.preloadChoreoTrajectories("Auto1_Part1",
   * "Auto1_Part2")}.
   *
   * @param names trajectory names, without extension
   */
  public void preloadChoreoTrajectories(String... names) {
    for (String name : names) {
      loadChoreo(name)
          .ifPresent(
              t -> {
                // Exercise the sampling path for both alliances
                t.sampleAt(0.0, false);
                t.sampleAt(0.0, true);
              });
    }
  }

  /** Clears the state of the Choreo feedback controllers. */
  private void resetChoreoControllers() {
    choreoXController.reset();
    choreoYController.reset();
    choreoHeadingController.reset();
  }

  /**
   * Returns a command that resets odometry to the starting pose of a Choreo
   * trajectory. The pose is
   * mirrored for the red alliance.
   */
  public Command choreoResetOdometry(String trajectoryName) {
    return run(coroutine -> {
      loadChoreo(trajectoryName)
          .flatMap(t -> t.getInitialPose(choreoMirrorForRed()))
          .ifPresent(this::setPose);
    })
        .named("ChoreoResetOdometry_" + trajectoryName);
  }

  /**
   * Same as {@link #choreoTrajectoryCmd(String, Map)} but ignoring event markers.
   *
   * @param trajectoryName trajectory name, without extension
   */
  public Command choreoTrajectoryCmd(String trajectoryName) {
    return choreoTrajectoryCmd(trajectoryName, Map.of());
  }

  /**
   * Returns a command that follows the named Choreo trajectory (loaded from
   * src/main/deploy/choreo) and stops the drive afterwards. Blue-origin
   * trajectories are mirrored
   * automatically on the red alliance. The trajectory comes from the cache: it is
   * loaded from disk
   * on first use, or earlier with {@link #preloadChoreoTrajectories(String...)}.
   * It ends when the
   * trajectory time has elapsed (after commanding the exact final sample), and
   * does nothing if
   * the file cannot be loaded.
   *
   * <p>
   * Event markers: each marker placed in the Choreo editor has a name and a
   * timestamp. When the
   * trajectory time reaches a marker, the action registered under the marker's
   * name in
   * {@code eventActions} runs once, in timestamp order. Markers without a
   * registered action are
   * only logged. Actions run inside the command's loop, so keep them short and
   * non-blocking (set a
   * target, start a mechanism); they are not separate commands and require
   * nothing.
   *
   * <p>
   * This uses ChoreoLib's low-level API: the published ChoreoLib 2027 alpha only
   * ships the
   * AutoFactory/AutoRoutine classes for Commands v2, so the markers are handled
   * here by hand.
   *
   * @param trajectoryName trajectory name, without extension
   * @param eventActions   marker name to action, e.g. {@code Map.of("intake", () ->
   *                       intake.start())}
   */
  public Command choreoTrajectoryCmd(String trajectoryName, Map<String, Runnable> eventActions) {
    return run(coroutine -> {
      Optional<Trajectory<SwerveSample>> loaded = loadChoreo(trajectoryName);
      if (loaded.isEmpty()) {
        return; // Choreo already reported the missing/invalid file
      }
      Trajectory<SwerveSample> trajectory = loaded.get();
      boolean mirror = choreoMirrorForRed();
      double totalTime = trajectory.getTotalTime();

      // Markers sorted by time, so they fire in order and only once
      var events = trajectory.events().stream()
          .sorted(Comparator.comparingDouble(e -> e.timestamp))
          .toList();
      int nextEvent = 0;

      // Don't let the PID state of a previous trajectory leak into this one
      resetChoreoControllers();

      double startTime = Timer.getTimestamp();
      double elapsed = 0.0;
      while (elapsed < totalTime) {
        // Fire every marker whose time has already passed
        while (nextEvent < events.size() && events.get(nextEvent).timestamp <= elapsed) {
          fireChoreoEvent(events.get(nextEvent).event, eventActions);
          nextEvent++;
        }

        Optional<SwerveSample> sample = trajectory.sampleAt(elapsed, mirror);
        if (sample.isEmpty()) {
          break;
        }
        followTrajectoryChoreo(sample.get());
        coroutine.yield();
        elapsed = Timer.getTimestamp() - startTime;
      }

      // Last cycle: command the exact final pose before stop() runs
      trajectory.sampleAt(totalTime, mirror).ifPresent(this::followTrajectoryChoreo);

      // Markers at the very end of the trajectory (not reached inside the loop)
      for (; nextEvent < events.size(); nextEvent++) {
        fireChoreoEvent(events.get(nextEvent).event, eventActions);
      }
      coroutine.yield();
    })
        .whenExited(this::stop)
        .named("ChoreoTrajectory_" + trajectoryName);
  }

  /** Runs the action registered for a Choreo event marker, or logs it if none exists. */
  private static void fireChoreoEvent(String eventName, Map<String, Runnable> eventActions) {
    Runnable action = eventActions.get(eventName);
    if (action == null) {
      Logger.recordOutput("Choreo/UnhandledEvent", eventName);
      return;
    }
    Logger.recordOutput("Choreo/LastEvent", eventName);
    action.run();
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
    resetChoreoControllers();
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
}