package org.firstinspires.ftc.teamcode.simple.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_TURRET_FLOWER_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_TURRET_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FLAP_OPEN_WAIT_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FLOWER_INTAKE_MAX_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.GARDEN_INTAKE_EXTRA_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SERVO2_DOWN_WAIT_S;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.simple.SimpleHardware;
import org.firstinspires.ftc.teamcode.simple.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.simple.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.SensorThread;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Mode;

/*
 * SIMPLE RED CLOSE AUTO - same paths and same steps as "Red Close Auto".
 *
 * You only edit sections 1, 2 and 3. The ROBOT SETUP at the bottom stays the same.
 *   1. POSES + PATHS   paste from the Pedro visualizer export
 *   2. ROUTINE         the order of everything, read it top to bottom
 *   3. MY SEQUENCES    small named step lists used by the routine
 *
 * How to write the routine (the building blocks are in AutoCommands, "a."):
 *   BEFORE a path   put the step on the line before:   a.intakeOn(),  a.path(gardenIntake()),
 *   AFTER a path    put the step on the line after:    a.path(gardenIntake()),  shootPollen(...),
 *   DURING a path   pass it to a.path(...):            a.path(flowerIntake(), a.spinUp()),
 *     at a point    a.at(0.5, cmd)       starts when the path is 50 % done
 *     after a time  a.after(1.2, cmd)    starts 1.2 s after the path started
 *   wait            a.pause(0.5)
 *
 * The timing numbers are in SimpleSettings (AUTONOMOUS section).
 */
@Autonomous(name = "Simple Blue Close Auto", group = "Simple", preselectTeleOp = "Simple TeleOp 3 (Ramp Full)")
public class SimpleBlueCloseAuto extends LinearOpMode {

    /** Where the robot was when the auto ended - a TeleOp could start from here. */
    public static Pose endPose = null;

    // =====================================================================================
    // 1. POSES + PATHS  (x, y in inches, heading in degrees)
    // =====================================================================================

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(53.38, 9.1984, -90);
    private final Pose start = poseFactory.of(53.38, 9.1985, -90);
    private final Pose start_2 = poseFactory.of(53.3829, 9.1986, -90);
    private final Pose gardenIntake = poseFactory.of(16.5391, 0.7117, 180);
    private final Pose flowerIntakeStart = poseFactory.of(16.5391, 0.7117, 180);
    private final Pose flowerIntake = poseFactory.of(44.7887, 115.5159, 90);
    private final Pose flowerIntakeControl1 = poseFactory.of(25.4284, 73.3184, 0);
    private final Pose park = poseFactory.of(9.5204, 110.9017, 90);

    public Path startPath() {
        return Paths.line(start, start_2).constant(start_2);
    }

    public Path gardenIntake() {
        return Paths.line(start_2, gardenIntake).constant(gardenIntake);
    }

    public Path flowerIntake() {
        return Paths.curve(flowerIntakeStart, flowerIntakeControl1, flowerIntake).linear(flowerIntakeStart, flowerIntake);
    }

    public Path park() {
        return Paths.line(flowerIntake, park).constant(park);
    }

    // =====================================================================================
    // 2. ROUTINE  - runs top to bottom
    // =====================================================================================

    private Command routine() {
        return sequential(
                // ---------- 1. drive a little + shoot the PRELOAD ----------
                a.step("path 1"),
                a.path(startPath(),
                        a.spinUp()),                          // DURING: flywheel spins up
                shootPollen("preload", AUTO_TURRET_POS),      // AFTER: shoot

                // ---------- 2. garden intake ----------
                a.step("garden intake"),
                a.path(gardenIntake(),
                        a.after(0.1, a.intakeOn())),          // DURING: intake on just after leaving
                keepIntaking(GARDEN_INTAKE_EXTRA_S),          // AFTER: keep intaking a moment

                // ---------- 3. drive to the flower, shoot the garden pollen ----------
                a.step("to flower"),
                a.path(flowerIntake(),
                        a.at(0.2, a.intakeOff()),             // DURING: intake off at 20 %
                        a.at(0.5, a.servo2Down()),            //         servo2 down at 50 %
                        a.at(0.5, a.spinUp())),               //         flywheel on at 50 %
                        a.at(0.8, a.intakeOn()),              //         flywheel on at 50 %
                shootPollen("garden pollen", AUTO_TURRET_FLOWER_POS),

                // ---------- 4. flower intake, then shoot it ----------
                flowerIntakeSequence(),
                shootPollen("flower pollen", AUTO_TURRET_FLOWER_POS),

                // ---------- 5. park ----------
                a.step("park"),
                a.path(park(),
                        a.stopAll(),                          // DURING: everything off
                        a.at(0.5, a.servo2Up()))                        //         servo2 back up
        );
    }

    // =====================================================================================
    // 3. MY SEQUENCES
    // =====================================================================================

    /**
     * Shoot all pollen: turret -> POLLEN mode -> flywheel at speed -> flap open -> feed until
     * the shot ends -> flap closed. The flywheel keeps spinning for the next shot.
     */
    private Command shootPollen(String name, double turretPos) {
        return sequential(
                a.step("shoot " + name),
                a.turret(turretPos),
                instant(() -> shooter.forceMode(Mode.POLLEN)),
                a.spinUp(),
                a.waitForSpeed(),
                a.flapOpen(),
                a.pause(FLAP_OPEN_WAIT_S),
                a.shootStart(),            // KICKBACK -> WAIT -> FEEDING
                a.waitForShotDone(),
                a.stopShooting(),          // feeder + intake off
                a.flapClose()
        );
    }

    /** At the flower: servo2 down, intake on until 4 pollen (or FLOWER_INTAKE_MAX_S), intake off. */
    private Command flowerIntakeSequence() {
        return sequential(
                a.step("flower intake"),
                a.servo2Down(),            // already down from the path, just to be sure
                a.pause(SERVO2_DOWN_WAIT_S),
                a.intakeOn(),              // also closes the flap + sets the pollen count to 0
                waitUntil(intake.pollen::isFull).raceWith(a.pause(FLOWER_INTAKE_MAX_S)),
                a.intakeOff()
        );
    }

    /** The intake is already on: keep it on for some seconds, then off. */
    private Command keepIntaking(double seconds) {
        return sequential(a.pause(seconds), a.intakeOff());
    }

    // =====================================================================================
    // ROBOT SETUP  (no need to change)
    // =====================================================================================

    private final SimpleHardware robot = new SimpleHardware();
    private Follower follower;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private SensorThread sensors;
    private AutoCommands a;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        Scheduler.reset();

        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        shooter = new ShooterSubsystem(robot);
        shooter.isAuto = true;         // use AUTO_POLLEN_VELOCITY / AUTO_NECTAR_VELOCITY
        intake = new IntakeSubsystem(robot, shooter);
        sensors = new SensorThread(robot, intake, shooter);
        sensors.useRampFull = false;   // auto: no ramp-full rule...
        sensors.countPollen = true;    // ...but the pollen count is on
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        a = new AutoCommands(follower, robot, intake, shooter, sensors);

        follower.setPose(startPose);
        follower.update();

        Command auto = sequential(
                RobotCommands.startPositions(intake, shooter),
                routine(),
                a.step("done"),
                a.stopAll()
        );

        // ---------- INIT: wait for START ----------
        while (opModeInInit()) {
            telemetry.addData("PLACE ROBOT AT", poseText(startPose));
            telemetry.addData("B1 / limit 1 / limit 2", "%s / %s / %s",
                    robot.isB1Broken(), robot.isLimit1Pressed(), robot.isLimit2Pressed());
            telemetry.addLine("Ready - press START");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ---------- RUN ----------
        try {
            robot.setTurret(AUTO_TURRET_POS);
            sensors.start();
            matchTimer.reset();
            loopTimer.reset();
            Scheduler.schedule(auto);

            while (opModeIsActive()) {
                double loopMs = loopTimer.milliseconds();
                loopTimer.reset();

                Scheduler.execute();     // the routine steps
                shooter.periodic();      // flywheel
                intake.periodic();       // intake + feeder
                follower.update();       // drive
                a.countLoop();

                showTelemetry(loopMs);
            }
        } finally {
            // always runs, even when STOP is pressed: turn everything off
            endPose = follower.pose();
            sensors.stop();
            intake.stop();
            shooter.stop();
            follower.stop();
            Scheduler.reset();
        }
    }

    private void showTelemetry(double loopMs) {
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Step", a.step);
        telemetry.addData("Pose", poseText(follower.pose()));
        telemetry.addData("Path done", "%.0f %%", follower.completion() * 100);
        telemetry.addData("SHOOTER", "%s %s  %.0f / %.0f", shooter.flywheel, shooter.mode,
                shooter.velocity, shooter.target);
        telemetry.addData("SHOT / INTAKE", "%s / %s", intake.shot, intake.intake);
        telemetry.addData("Pollen", intake.pollen.getCount());
        telemetry.addData("Loop", "%.1f ms", loopMs);
        telemetry.update();
    }

    private static String poseText(Pose p) {
        return String.format("x %.1f  y %.1f  h %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
