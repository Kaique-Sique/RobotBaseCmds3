/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.commands.drive;

import static br.com.megazord7563.constants.DriveConstants.ANGLE_KD;
import static br.com.megazord7563.constants.DriveConstants.ANGLE_KP;
import static br.com.megazord7563.constants.DriveConstants.ANGLE_MAX_ACCELERATION;
import static br.com.megazord7563.constants.DriveConstants.ANGLE_MAX_VELOCITY;
import static br.com.megazord7563.constants.DriveConstants.FF_RAMP_RATE;
import static br.com.megazord7563.constants.DriveConstants.WHEEL_RADIUS_RAMP_RATE;
import static br.com.megazord7563.constants.RobotConstants.DEADBAND;
import static org.wpilib.units.Units.*;
import static br.com.megazord7563.constants.DriveConstants.*;


import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

import br.com.megazord7563.constants.RobotConstants;
import br.com.megazord7563.mechanisms.drive.Drive;
import br.com.megazord7563.util.JoystickUtil;
/**
 * Provides command factories for controlling and characterizing the robot's drivetrain.
 *
 * <p>This class centralizes drivetrain-related commands, including joystick-based driving,
 * heading control, feedforward characterization, wheel radius characterization, and
 * odometry management.
 *
 * <p>All commands are created using the drivetrain subsystem and are named for easier
 * identification during debugging and telemetry analysis.
 *
 * <p>This is a utility class and cannot be instantiated.
 */
public class DriveCommands {
    // prevent intance this class
    private DriveCommands() {
    }

    /**
     * Creates a command that drives the robot using joystick inputs.
     *
     * <p>
     * Converts joystick inputs into field-relative chassis velocities,
     * applying deadband, input shaping, rotation sensitivity, and the current drive
     * speed mode.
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
    public static Command joystickDrive(
            Drive drive,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier omegaSupplier,
            BooleanSupplier leftStick) {

        return drive.runRepeatedly(
                () -> {
                    // Apply deadband and cubic input shaping to the translation axes.
                    Translation2d linearVelocity = JoystickUtil.getLinearVelocityFromJoysticks(
                            Math.pow(MathUtil.applyDeadband(xSupplier.getAsDouble(), DEADBAND), 3),
                            Math.pow(MathUtil.applyDeadband(ySupplier.getAsDouble(), DEADBAND), 3));

                    // Apply deadband and cubic input shaping to the rotation axis.
                    double omega = Math.pow(
                            MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND),
                            3);

                    // Adjust rotational sensitivity based on the left stick button.
                    double omegaMultiplier = leftStick.getAsBoolean() ? 0.6 : 0.8;
                    omega *= omegaMultiplier;

                    // Scale the requested velocities according to the current drive speed mode.
                    double speedMultiplier = drive.getCurrentDriveSpeedMode().getSpeedMultiplier();

                    ChassisVelocities speeds = new ChassisVelocities(
                            linearVelocity.getX()
                                    * drive.getMaxLinearSpeedMetersPerSec()
                                    * speedMultiplier,
                            linearVelocity.getY()
                                    * drive.getMaxLinearSpeedMetersPerSec()
                                    * speedMultiplier,
                            omega * drive.getMaxAngularSpeedRadPerSec());

                    // Reverse the driver perspective when the robot is on the red alliance.
                    boolean isRedAlliance = MatchState.getAlliance()
                            .filter(alliance -> alliance == Alliance.RED)
                            .isPresent();

                    // Calculate the driver-relative orientation for field-relative driving.
                    Rotation2d driverRotation = isRedAlliance
                            ? drive.getRotation().plus(Rotation2d.fromRadians(Math.PI))
                            : drive.getRotation();

                    // Convert the requested velocities to field-relative speeds and apply them.
                    drive.runVelocity(speeds.toFieldRelative(driverRotation));
                })
                .named("Joystick Drive");
    }

    /**
     * Creates a command that drives the robot using joystick translation inputs
     * while maintaining a target heading through a profiled PID controller.
     *
     * <p>
     * Translation is controlled directly by the joystick (with deadband applied),
     * while angular velocity is automatically calculated to reach and maintain the
     * desired heading.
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
    public static Command joystickDriveAtAngle(
            Drive drive,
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

        return drive.runRepeatedly(
                () -> {

                    // Reset the controller using the current robot heading when the
                    // command starts, preventing previous controller state from affecting
                    // the initial rotational response.
                    if (!initialized[0]) {
                        angleController.reset(drive.getRotation().getRadians());
                        initialized[0] = true;
                    }

                    // Apply deadband to the translation axes, then convert the joystick
                    // inputs into a normalized translation vector.
                    Translation2d linearVelocity = JoystickUtil.getLinearVelocityFromJoysticks(
                            MathUtil.applyDeadband(xSupplier.getAsDouble(), DEADBAND),
                            MathUtil.applyDeadband(ySupplier.getAsDouble(), DEADBAND));

                    // Calculate the required angular velocity to reach the desired heading.
                    // The current robot heading is used as the measurement, while the
                    // supplied rotation represents the target heading.
                    double omega = angleController.calculate(
                            drive.getRotation().getRadians(),
                            rotationSupplier.get().getRadians());

                    // Scale translation according to the maximum linear speed and
                    // the currently selected drive speed mode.
                    double speedMultiplier = drive.getMaxLinearSpeedMetersPerSec()
                            * drive.getCurrentDriveSpeedMode().getSpeedMultiplier();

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
                            ? drive.getRotation().plus(Rotation2d.fromRadians(Math.PI))
                            : drive.getRotation();

                    // Convert the requested chassis velocities into field-relative
                    // velocities and send them to the drivetrain.
                    drive.runVelocity(speeds.toFieldRelative(driverRotation));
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
    public static Command feedforwardCharacterization(Drive drive) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();

        return drive.run(
                coro -> {
                    // Clear previously collected characterization data.
                    velocitySamples.clear();
                    voltageSamples.clear();

                    // Keep the modules stationary while they orient.
                    drive.runCharacterization(0.0);

                    // Allow the modules to fully orient before starting the voltage ramp.
                    coro.wait(Seconds.of(FF_START_DELAY));

                    // Start the characterization timer.
                    timer.restart();

                    // Continuously increase the applied voltage and collect measurements.
                    while (true) {
                        // Calculate the requested voltage based on elapsed time.
                        double voltage = timer.get() * FF_RAMP_RATE;

                        // Apply the characterization voltage.
                        drive.runCharacterization(voltage);

                        // Record the corresponding velocity and voltage measurements.
                        velocitySamples.add(drive.getFFCharacterizationVelocity());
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
    public static Command wheelRadiusCharacterization(Drive drive) {
        WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

        return drive.run(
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
                        drive.runVelocity(
                                new ChassisVelocities(0.0, 0.0, speed));

                        // Wait for the modules to fully orient before recording measurements.
                        if (!measurementStarted && timer.get() >= 1.0) {
                            // Record the initial wheel positions and gyro heading.
                            state.positions = drive.getWheelRadiusCharacterizationPositions();

                            state.lastAngle = drive.getRotation();
                            state.gyroDelta = 0.0;

                            measurementStarted = true;
                        } else if (measurementStarted) {
                            // Read the current robot heading.
                            Rotation2d rotation = drive.getRotation();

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
                            double[] positions = drive.getWheelRadiusCharacterizationPositions();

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
                            double wheelRadius = (state.gyroDelta * Drive.DRIVE_BASE_RADIUS)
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
    public static Command resetOdometry(Drive drive, Pose2d pose) {
        return drive.run(
                coroutine -> {
                    drive.setPose(pose);
                })
                .named("Reset Odometry to " + pose.toString());
    }

    /**
     * Creates a command that resets the drivetrain odometry to the origin.
     *
     * @return a command that resets the drivetrain odometry to the origin
     */
    public static Command resetOdometry(Drive drive) {
        return resetOdometry(drive, Pose2d.ZERO);
    }
}