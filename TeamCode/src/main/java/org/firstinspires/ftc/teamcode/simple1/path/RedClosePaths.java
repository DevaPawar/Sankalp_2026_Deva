package org.firstinspires.ftc.teamcode.simple1.path;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED close auto - poses + paths (pathV1 format). Same numbers as simple/auto/SimpleRedCloseAuto.
 * Pedro field (Pedro v3 visualizer): 141.5 x 141.5 in, (0,0) bottom-left, x right, y up,
 * heading in DEGREES here (CCW +). Red works on the LEFT side: garden bottom-left, top flower,
 * park at the red bracket top-left. Paste new numbers from the Pedro visualizer export.
 */
public class RedClosePaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(53.38, 9.1984, 90);
    private final Pose start2 = poseFactory.of(53.3829, 9.1986, 90);
    private final Pose gardenIntake = poseFactory.of(18.5391, 12.1986, 180);
    private final Pose flowerIntakeControl1 = poseFactory.of(25.4284, 73.3184, 0);
    private final Pose flowerIntake = poseFactory.of(45.7887, 129.5159, 90);
    private final Pose park = poseFactory.of(9.5204, 112.9017, 90);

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
