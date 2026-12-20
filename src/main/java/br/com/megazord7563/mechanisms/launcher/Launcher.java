/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.launcher;

import br.com.megazord7563.constants.LauncherConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.driverstation.RobotState;

/** Four-motor flywheel launcher controlled by a Commands v3 state machine. */
public class Launcher implements MechanismModel {

    /** States requested by other mechanisms, commands or operator bindings. */
    public enum WantedState {
        /** Stop the flywheel. */
        IDLE,
        /** Run the flywheel at its low-speed target. */
        LOW_SPEED,
        /** Run the flywheel at the shooting target velocity. */
        SHOOT
    }

    /** State currently executed by the launcher state machine. */
    public enum SystemState {
        IDLE,
        LOW_SPEED,
        SHOOT
    }

    private final LauncherIO io;
    private final LauncherIOInputsAutoLogged inputs = new LauncherIOInputsAutoLogged();
    private final StateMachine stateMachine = new StateMachine("Launcher");

    private WantedState wantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLE;
    private int transitionCount = 0;
    private long stateEnteredTimestamp = Logger.getTimestamp();
    private double targetVelocityRps = 0.0;

    /** Creates the launcher and defines its state transitions. */
    public Launcher(LauncherIO io) {
        this.io = io;

        var idle = addState(SystemState.IDLE, loopCommand("Launcher Idle", this::applyIdle));
        var lowSpeed = addState(
                SystemState.LOW_SPEED, loopCommand("Launcher Low Speed", this::applyLowSpeed));
        var shoot = addState(SystemState.SHOOT, loopCommand("Launcher Shoot", this::applyShoot));

        bind(idle, WantedState.IDLE, lowSpeed, shoot);
        bind(lowSpeed, WantedState.LOW_SPEED, idle, shoot);
        bind(shoot, WantedState.SHOOT, idle, lowSpeed);

        stateMachine.setInitialState(idle);
    }

    private void bind(StateMachine.State target, WantedState wanted, StateMachine.State... sources) {
        stateMachine.switchFromAny(sources).to(target).when(() -> wantedState == wanted);
    }

    private StateMachine.State addState(SystemState state, Command command) {
        var mechanismState = stateMachine.addState(command);
        mechanismState.onEnter(() -> {
            Logger.recordOutput(
                    "Launcher/Transition",
                    systemState + " -> " + state + " (wanted=" + wantedState + ")");
            Logger.recordOutput("Launcher/TransitionCount", ++transitionCount);
            systemState = state;
            stateEnteredTimestamp = Logger.getTimestamp();
        });
        return mechanismState;
    }

    private Command loopCommand(String name, Runnable action) {
        return run(coroutine -> {
            while (true) {
                Logger.recordOutput("Launcher/ActiveCommand", name);
                action.run();
                coroutine.yield();
            }
        }).named(name);
    }

    private void applyIdle() {
        commandVelocity(0.0);
    }

    private void applyLowSpeed() {
        commandVelocity(LauncherConstants.LOW_SPEED_RPS);
    }

    private void applyShoot() {
        commandVelocity(LauncherConstants.SHOOT_RPS);
    }

    private void commandVelocity(double velocityRps) {
        targetVelocityRps = Math.max(0.0, velocityRps);
        Logger.recordOutput("Launcher/Setpoint/VelocityRps", targetVelocityRps);
        io.setVelocity(targetVelocityRps);
    }

    /** Updates motor inputs, logs telemetry and schedules the state machine while enabled. */
    @Override
    public void periodic() {
        if (RobotState.isEnabled()) {
            Scheduler.getDefault().schedule(stateMachine);
        }

        io.updateInputs(inputs);
        Logger.processInputs("Launcher", inputs);

        Logger.recordOutput("Launcher/WantedState", wantedState);
        Logger.recordOutput("Launcher/SystemState", systemState);
        Logger.recordOutput(
                "Launcher/TimeInStateSec",
                (Logger.getTimestamp() - stateEnteredTimestamp) * 1e-6);
        Logger.recordOutput("Launcher/Enabled", RobotState.isEnabled());
        Logger.recordOutput(
                "Launcher/StateMachineRunning",
                Scheduler.getDefault().isRunning(stateMachine));
        Logger.recordOutput("Launcher/TargetVelocityRps", targetVelocityRps);
        Logger.recordOutput("Launcher/MeasuredVelocityRps", inputs.leaderVelocityRps);
        Logger.recordOutput(
                "Launcher/AllMotorsConnected",
                inputs.leaderConnected
                        && inputs.alignedFollowerConnected
                        && inputs.opposedFollowerOneConnected
                        && inputs.opposedFollowerTwoConnected);
    }

    /** Immediately stops the flywheel when the robot becomes disabled. */
    @Override
    public void onDisable() {
        wantedState = WantedState.IDLE;
        commandVelocity(0.0);
    }

    /** Returns the state machine command. */
    public Command getStateMachine() {
        return stateMachine;
    }

    /** Requests a launcher state; the request takes effect on the next scheduler loop. */
    public void setWantedState(WantedState wantedState) {
        if (wantedState != this.wantedState) {
            Logger.recordOutput(
                    "Launcher/WantedStateRequest", this.wantedState + " -> " + wantedState);
        }
        this.wantedState = wantedState;
    }

    /** Returns the most recently requested state. */
    public WantedState getWantedState() {
        return wantedState;
    }

    /** Returns the state currently executed by the state machine. */
    public SystemState getSystemState() {
        return systemState;
    }

    /** Returns the measured flywheel velocity in rotations per second. */
    public double getVelocityRps() {
        return inputs.leaderVelocityRps;
    }

    /** Returns the currently commanded flywheel velocity in rotations per second. */
    public double getTargetVelocityRps() {
        return targetVelocityRps;
    }
}
