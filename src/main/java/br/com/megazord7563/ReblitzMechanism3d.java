package br.com.megazord7563;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

import lombok.Getter;
import lombok.Setter;

public class ReblitzMechanism3d {

    private static ReblitzMechanism3d instance;

    private ReblitzMechanism3d() {}

    public static ReblitzMechanism3d getInstance() {
        if (instance == null) {
            instance = new ReblitzMechanism3d();
        }
        return instance;
    }


    @Getter @Setter
    private Pose3d hoodPose3d = new Pose3d();

    @Getter @Setter
    private Pose3d hooperPose3d = new Pose3d();

    @Getter @Setter
    private Pose3d intakePose3d = new Pose3d();

    /**
     * Updates and logs all mechanism poses.
     */
    /**
 * Updates and logs all mechanism poses.
 *
 * @param intakeAngleRad current intake pivot angle in radians
 */
public void log() {

    Logger.recordOutput("SimulatedRotation", States.getInstance().getRobotRotation().rotateBy(Rotation2d.CW_90DEG));
    
    Logger.recordOutput(
        "Mechanism3d",
        hoodPose3d,
        hooperPose3d,
        intakePose3d
    );
}
}