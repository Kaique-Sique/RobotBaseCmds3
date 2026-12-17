/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import br.com.megazord7563.constants.RobotConstants;
import br.com.megazord7563.constants.RobotConstants.Mode;
import br.com.megazord7563.constants.TunerConstants;
import br.com.megazord7563.mechanisms.MegaMechanismModel;
import br.com.megazord7563.mechanisms.drive.Drive;
import br.com.megazord7563.mechanisms.drive.GyroIO;
import br.com.megazord7563.mechanisms.drive.GyroIOPigeon2;
import br.com.megazord7563.mechanisms.drive.ModuleIO;
import br.com.megazord7563.mechanisms.drive.ModuleIOSim;
import br.com.megazord7563.mechanisms.drive.ModuleIOTalonFX;
import java.util.ArrayList;

import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;

/**
 * Container that builds every robot mechanism and runs their periodic methods.
 *
 * <p>The IO implementation of each mechanism is chosen according to the current robot mode (real,
 * simulation or log replay). Use {@link #getInstance()} to access the single instance.
 */
public class Systems {

  /** Swerve drive mechanism. */
  private final Drive drive;

  /** Every mechanism whose periodic method is called by {@link #run()}. */
  private final ArrayList<MegaMechanismModel> mechanisms = new ArrayList<MegaMechanismModel>();

  private static Systems instance = null;

  /**
   * Returns the single instance of this class, creating it on the first call using {@link
   * RobotConstants#CURRENT_MODE}.
   *
   * @return the shared {@code Systems} instance
   */
  public static Systems getInstance() {
    if (instance == null) {
      instance = new Systems(RobotConstants.CURRENT_MODE);
    }
    return instance;
  }

  /**
   * Creates all mechanisms with the IO implementations that match the given mode.
   *
   * @param currentMode the mode the robot code is running in
   */
  private Systems(Mode currentMode) {
    switch (currentMode) {
      case REAL:
        // Real robot: instantiate the hardware IO implementations.
        // ModuleIOTalonFX is intended for modules with a TalonFX drive motor,
        // a TalonFX turn motor and a CANcoder.
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        break;

      case SIM:
        // Simulation: instantiate the physics sim IO implementations.
        // The empty gyro makes Drive estimate the heading from the module kinematics.
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        break;

      default:
        // Log replay: empty IO implementations, so inputs come only from the log file.
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    mechanisms.add(drive);
    Scheduler.getDefault().addPeriodic(this::run);
  }

  /** Runs the periodic method of every mechanism. Call once per robot loop. */
  public void run() {
    mechanisms.forEach(MegaMechanismModel::periodic);
    
  }
}