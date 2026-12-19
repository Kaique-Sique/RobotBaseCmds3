/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;

import br.com.megazord7563.util.geometry.GeomUtil;
import lombok.Getter;
import lombok.Setter;
import lombok.experimental.ExtensionMethod;

/**
 * Manages the 3D poses of the robot's mechanisms and logs them to AdvantageKit.
 *
 * <p>Uses the singleton pattern to provide a centralized instance for updating
 * and accessing mechanism poses throughout the robot code.
 */
@ExtensionMethod({ GeomUtil.class })
public class ReblitzMechanism3d {

    /** Singleton instance of the mechanism visualization manager. */
    private static ReblitzMechanism3d instance;

    /** Private constructor to prevent external instantiation. */
    private ReblitzMechanism3d() {
    };

    /**
     * Returns the singleton instance of the mechanism visualization manager.
     *
     * @return the shared ReblitzMechanism3d instance
     */
    public static ReblitzMechanism3d getInstance() {
        if (instance == null) {
            instance = new ReblitzMechanism3d();
        }
        return instance;
    }

    /** Current 3D pose of the hood mechanism. */
    @Getter @Setter private Pose3d hoodPose3d = new Pose3d();

    /** Current 3D pose of the hooper mechanism. */
    @Getter @Setter private Pose3d hooperPose3d = new Pose3d();

    /** Current 3D pose of the intake mechanism. */
    @Getter @Setter private Pose3d intakePose3d = new Pose3d();

    /**
     * Logs all mechanism poses to AdvantageKit for 3D visualization.
     *
     * <p>All poses are recorded under the "Mechanism3d" key.
     */
    public void log() {
        Logger.recordOutput(
                "Mechanism3d", hoodPose3d, hooperPose3d, intakePose3d);
    }
}