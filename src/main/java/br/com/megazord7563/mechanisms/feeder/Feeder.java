/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.feeder;

import br.com.megazord7563.constants.FeederConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.driverstation.RobotState;

/** Three-motor feeder mechanism controlled by a Commands v3 state machine. */
public class Feeder implements MechanismModel {

    /** States requested by other mechanisms, commands or operator bindings. */
    public enum WantedState {
        /** Stop the feeder rollers. */
        IDLE,
        /** Feed a game piece toward the shooter. */
        SHOT,
        /** Eject a game piece out of the feeder. */
        OUTTAKE
    }

    /** State currently executed by the feeder state machine. */
    public enum SystemState {
        IDLE,
        SHOT,
        OUTTAKE
    }

    private final FeederIO io;
    private final FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();
    private final StateMachine stateMachine = new StateMachine("Feeder");

    private WantedState wantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLE;
    private int transitionCount = 0;
    private long stateEnteredTimestamp = Logger.getTimestamp();
    private double commandedOutput = 0.0;

    /** Creates the feeder and defines its state transitions. */
    public Feeder(FeederIO io) {
        this.io = io;

        var idle = addState(SystemState.IDLE, loopCommand("Feeder Idle", this::applyIdle));
        var shot = addState(SystemState.SHOT, loopCommand("Feeder Shot", this::applyShot));
        var outtake = addState(SystemState.OUTTAKE, loopCommand("Feeder Outtake", this::applyOuttake));

        bind(idle, WantedState.IDLE, shot, outtake);
        bind(shot, WantedState.SHOT, idle, outtake);
        bind(outtake, WantedState.OUTTAKE, idle, shot);

        stateMachine.setInitialState(idle);
    }

    private void bind(StateMachine.State target, WantedState wanted, StateMachine.State... sources) {
        stateMachine.switchFromAny(sources).to(target).when(() -> wantedState == wanted);
    }

    private StateMachine.State addState(SystemState state, Command command) {
        var mechanismState = stateMachine.addState(command);
        mechanismState.onEnter(() -> {
            Logger.recordOutput(
                    "Feeder/Transition",
                    systemState + " -> " + state + " (wanted=" + wantedState + ")");
            Logger.recordOutput("Feeder/TransitionCount", ++transitionCount);
            systemState = state;
            stateEnteredTimestamp = Logger.getTimestamp();
        });
        return mechanismState;
    }

    private Command loopCommand(String name, Runnable action) {
        return run(coroutine -> {
            while (true) {
                Logger.recordOutput("Feeder/ActiveCommand", name);
                action.run();
                coroutine.yield();
            }
        }).named(name);
    }

    private void applyIdle() {
        commandOutput(0.0);
    }

    private void applyShot() {
        commandOutput(FeederConstants.SHOT_OUTPUT);
    }

    private void applyOuttake() {
        commandOutput(FeederConstants.OUTTAKE_OUTPUT);
    }

    private void commandOutput(double output) {
        commandedOutput = Math.clamp(output, -1.0, 1.0);
        Logger.recordOutput("Feeder/Setpoint/Output", commandedOutput);
        Logger.recordOutput("Feeder/Setpoint/Voltage", commandedOutput * 12.0);
        io.setOutput(commandedOutput);
    }

    /** Updates motor inputs, logs telemetry and schedules the state machine while enabled. */
    @Override
    public void periodic() {
        if (RobotState.isEnabled()) {
            Scheduler.getDefault().schedule(stateMachine);
        }

        io.updateInputs(inputs);
        Logger.processInputs("Feeder", inputs);

        Logger.recordOutput("Feeder/WantedState", wantedState);
        Logger.recordOutput("Feeder/SystemState", systemState);
        Logger.recordOutput("Feeder/TimeInStateSec", (Logger.getTimestamp() - stateEnteredTimestamp) * 1e-6);
        Logger.recordOutput("Feeder/Enabled", RobotState.isEnabled());
        Logger.recordOutput("Feeder/StateMachineRunning", Scheduler.getDefault().isRunning(stateMachine));
        Logger.recordOutput("Feeder/CommandedOutput", commandedOutput);
        Logger.recordOutput(
                "Feeder/AllMotorsConnected",
                inputs.leaderConnected && inputs.followerOneConnected && inputs.followerTwoConnected);
    }

    /** Immediately stops the feeder when the robot becomes disabled. */
    @Override
    public void onDisable() {
        wantedState = WantedState.IDLE;
        commandOutput(0.0);
    }

    /** Returns the state machine command. */
    public Command getStateMachine() {
        return stateMachine;
    }

    /** Requests a feeder state; the request takes effect on the next scheduler loop. */
    public void setWantedState(WantedState wantedState) {
        if (wantedState != this.wantedState) {
            Logger.recordOutput("Feeder/WantedStateRequest", this.wantedState + " -> " + wantedState);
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

    /** Returns the measured leader roller velocity in radians per second. */
    public double getVelocityRadPerSec() {
        return inputs.leaderVelocityRadPerSec;
    }
}
