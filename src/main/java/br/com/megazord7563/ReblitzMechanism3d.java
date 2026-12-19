package br.com.megazord7563;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import br.com.megazord7563.util.LoggedTunableNumber;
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

    /**
     * Defines tunable 3D coordinates and rotations for a mechanism.
     */
    private static class TunablePose3d {

        private final LoggedTunableNumber x;
        private final LoggedTunableNumber y;
        private final LoggedTunableNumber z;

        private final LoggedTunableNumber roll;
        private final LoggedTunableNumber pitch;
        private final LoggedTunableNumber yaw;

        TunablePose3d(String key) {
            x = new LoggedTunableNumber(key + "/X", 0.0);
            y = new LoggedTunableNumber(key + "/Y", 0.0);
            z = new LoggedTunableNumber(key + "/Z", 0.0);

            roll = new LoggedTunableNumber(key + "/Roll", 0.0);
            pitch = new LoggedTunableNumber(key + "/Pitch", 0.0);
            yaw = new LoggedTunableNumber(key + "/Yaw", 0.0);
        }

        Pose3d get() {
            return new Pose3d(
                new Translation3d(x.get(), y.get(), z.get()),
                new Rotation3d(
                    Math.toRadians(roll.get()),
                    Math.toRadians(pitch.get()),
                    Math.toRadians(yaw.get())
                )
            );
        }
    }

    private final TunablePose3d hoodTunable =
        new TunablePose3d("Mechanism3d/Hood");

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
    hoodPose3d = hoodTunable.get();
    
    Logger.recordOutput(
        "Mechanism3d",
        hoodPose3d,
        hooperPose3d,
        intakePose3d
    );
}
}