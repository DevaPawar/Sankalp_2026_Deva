package org.firstinspires.ftc.teamcode.simple1.auto;

import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_FLOWER_INTAKE_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_GARDEN_INTAKE_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_PATH_TIMEOUT_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_SERVO2_DOWN_WAIT_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_SPINUP_TIMEOUT_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_TURRET_FLOWER;
import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_TURRET_PRELOAD;
import static org.firstinspires.ftc.teamcode.simple1.sequence.AutoSequences.*;
import static org.firstinspires.ftc.teamcode.simple1.sequences.InitSequence.initSequence;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.simple1.commands.AtPathFraction;
import org.firstinspires.ftc.teamcode.simple1.commands.PathCommand;
import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.simple1.path.BlueClosePaths;
import org.firstinspires.ftc.teamcode.simple1.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem7;

/*
 * BLUE CLOSE AUTO V7 (FTCLib + PathCommand, pathV1Auto format).
 * Same route as RedCloseAutoV7 (field turned 180 deg - see BlueClosePaths), and with simple1's TeleOp 7 parts:
 *   shooter  ShooterSubsystem7 (hub PIDF, SHOOTER7_*)
 *   intake   until b1-b4 all broken (feeder off at b2 + b3), timeout per step
 *   shoot    flap open, SLOW 0.5 feed, until b1-b4 all clear (CLEAR_S) or SHOT_MAX_S
 *   turret   AUTO_TURRET_PRELOAD / AUTO_TURRET_FLOWER (both 0.5 = front until measured)
 * Paths: simple1/path/BlueClosePaths. Numbers: simple1/Globals (AUTONOMOUS section).
 *
 * ROUTINE
 *   1. tiny move, flywheels spin up, wait for speed (max AUTO_SPINUP_TIMEOUT_S), shoot the PRELOAD
 *   2. drive to the garden, intake on just after leaving, keep intaking until full (max AUTO_GARDEN_INTAKE_S)
 *   3. drive to the flower: intake off at 20 %, servo2 down + turret at 50 %, shoot the garden pollen
 *   4. flower intake until full (max AUTO_FLOWER_INTAKE_S), shoot it
 *   5. park: everything off, servo2 up at 50 %
 *
 * initialize() runs once at INIT (servos move to start positions), run() every loop after START.
 */
@Autonomous(name = "simple1 Blue Close Auto V7", group = "simple1", preselectTeleOp = "Simple TeleOp 7 (Cycles, hub PIDF)")
public class BlueCloseAutoV7 extends CommandOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    private Follower follower;
    private BlueClosePaths path;
    private IntakeSubsystem intakeSS;
    private ShooterSubsystem7 shooterSS;

    private String step = "init";
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean firstLoop = true;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();

        robot.init(hardwareMap);                    // bulk caching MANUAL
        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem7(robot);   // hub PIDF flywheels

        path = new BlueClosePaths();
        follower = Constants.create(hardwareMap);
        follower.setPose(path.start);
        follower.update();

        schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, AUTO_TURRET_PRELOAD),

                // ---------- 1. tiny move + shoot the PRELOAD ----------
                step("preload"),
                new ParallelCommandGroup(
                        new PathCommand(follower, path.startPath(), AUTO_PATH_TIMEOUT_S),
                        spinUp(shooterSS)),
                waitForSpeed(shooterSS, AUTO_SPINUP_TIMEOUT_S),
                shootAll(robot, intakeSS, shooterSS),

                // ---------- 2. garden intake ----------
                step("garden intake"),
                new ParallelCommandGroup(
                        new PathCommand(follower, path.gardenIntake(), AUTO_PATH_TIMEOUT_S),
                        new SequentialCommandGroup(new WaitCommand(100), intakeOn(intakeSS, shooterSS))),
                intakeUntilFull(robot, intakeSS, shooterSS, AUTO_GARDEN_INTAKE_S),

                // ---------- 3. to the flower, shoot the garden pollen ----------
                step("to flower"),
                new ParallelCommandGroup(
                        new PathCommand(follower, path.flowerIntake(), AUTO_PATH_TIMEOUT_S),
                        new SequentialCommandGroup(new AtPathFraction(follower, 0.2), intakeOff(intakeSS)),
                        new SequentialCommandGroup(new AtPathFraction(follower, 0.5),
                                servo2Down(shooterSS), turret(robot, AUTO_TURRET_FLOWER))),
                waitForSpeed(shooterSS, AUTO_SPINUP_TIMEOUT_S),
                step("shoot garden pollen"),
                shootAll(robot, intakeSS, shooterSS),

                // ---------- 4. flower intake, shoot it ----------
                step("flower intake"),
                servo2Down(shooterSS),                       // already down, just to be sure
                new WaitCommand((long) (AUTO_SERVO2_DOWN_WAIT_S * 1000)),
                intakeUntilFull(robot, intakeSS, shooterSS, AUTO_FLOWER_INTAKE_S),
                waitForSpeed(shooterSS, AUTO_SPINUP_TIMEOUT_S),
                step("shoot flower pollen"),
                shootAll(robot, intakeSS, shooterSS),

                // ---------- 5. park ----------
                step("park"),
                new ParallelCommandGroup(
                        new PathCommand(follower, path.park(), AUTO_PATH_TIMEOUT_S),
                        stopAll(intakeSS, shooterSS),
                        new SequentialCommandGroup(new AtPathFraction(follower, 0.5), servo2Up(shooterSS))),
                step("done")
        ));

        while (opModeInInit()) {
            robot.clearBulkCache();
            telemetry.addLine("simple1 Blue Close Auto V7 - Ready");
            telemetry.addData("PLACE ROBOT AT", "x %.1f  y %.1f  h %.0f deg",
                    path.start.x(), path.start.y(), Math.toDegrees(path.start.heading()));
            telemetry.addData("B1 / B2 / B3 / B4", "%b / %b / %b / %b",
                    robot.isB1Broken(), robot.isB2Broken(), robot.isB3Broken(), robot.isB4Broken());
            telemetry.update();
        }
    }

    @Override
    public void run() {
        if (firstLoop) {
            firstLoop = false;
            matchTimer.reset();
        }
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        robot.clearBulkCache();
        super.run();          // CommandScheduler.run(): routine + subsystem periodic (flywheel PIDF, intake powers)
        follower.update();

        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Step", step);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Path done", "%.0f %%  (busy %b)", follower.completion() * 100, follower.isBusy());
        telemetry.addData("Shooter", "%s  ready %b  v1 %.0f / %.0f  v2 %.0f / %.0f", shooterSS.shooter,
                shooterSS.isReadyToShoot(), shooterSS.v1, shooterSS.target1, shooterSS.v2, shooterSS.target2);
        telemetry.addData("B1 / B2 / B3 / B4", "%b / %b / %b / %b",
                robot.isB1Broken(), robot.isB2Broken(), robot.isB3Broken(), robot.isB4Broken());
        telemetry.addData("Intake / Feeder", "%s / %s   Flap %s", intakeSS.intake, intakeSS.feeder, shooterSS.flap);
        telemetry.addData("Loop", "%.1f ms", loopMs);
        telemetry.update();
    }

    @Override
    public void reset() {
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        super.reset();
    }

    /** Shows the step name on telemetry. */
    private InstantCommand step(String name) {
        return new InstantCommand(() -> step = name);
    }
}
