package org.firstinspires.ftc.teamcode.simple1.path;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * BLUE close auto - poses + paths (pathV1 format).
 * = RedClosePaths turned 180 deg around the field centre (70.75, 70.75), checked against the
 *   Pedro v3 field image (2026-11-29): blue garden top-right, bottom flower, park at the blue
 *   bracket bottom-right, start at the top facing DOWN.
 *   x -> 141.5 - x,   y -> 141.5 - y,   heading -> heading + 180
 * Pedro field: 141.5 x 141.5 in, (0,0) bottom-left, heading in DEGREES here (CCW +).
 * Measure on the field and paste better numbers from the Pedro visualizer if needed.
 */
public class BlueClosePaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(88.12, 132.3016, -90);
    private final Pose start2 = poseFactory.of(88.1171, 132.3014, -90);
    private final Pose gardenIntake = poseFactory.of(122.9609, 129.3014, 0);
    private final Pose flowerIntakeControl1 = poseFactory.of(116.0716, 68.1816, 180);
    private final Pose flowerIntake = poseFactory.of(95.7113, 11.9841, -90);
    private final Pose park = poseFactory.of(131.9796, 28.5983, -90);

    /** Tiny move at the start (shoot the preload from the start spot). */
    public Path startPath() {
        return Paths.line(start, start2).constant(start2);
    }

    public Path gardenIntake() {
        return Paths.line(start2, gardenIntake).constant(gardenIntake);
    }

    public Path flowerIntake() {
        return Paths.curve(gardenIntake, flowerIntakeControl1, flowerIntake).linear(gardenIntake, flowerIntake);
    }

    public Path park() {
        return Paths.line(flowerIntake, park).constant(park);
    }
}
