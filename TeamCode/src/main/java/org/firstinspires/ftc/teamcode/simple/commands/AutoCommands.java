package org.firstinspires.ftc.teamcode.simple.commands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_PATH_TIMEOUT_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_SETTLE_TIMEOUT_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_SHOT_TIMEOUT_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_SPINUP_TIMEOUT_S;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.simple.SimpleHardware;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem.Intake;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem.Shot;
import org.firstinspires.ftc.teamcode.simple.subsystems.SensorThread;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flap;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flywheel;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Servo2;

/*
 * BUILDING BLOCKS FOR AUTONOMOUS, as Ivy commands. Any auto can use these.
 *
 * Ivy pieces used here (on top of instant / parallel / conditional from RobotCommands):
 *   sequential(a, b, c)    run a, then b, then c (each waits for the one before to finish)
 *   waitMs(ms)             wait this many milliseconds
 *   waitUntil(test)        wait until test is true
 *   a.raceWith(b)          run a and b together, stop both as soon as ONE finishes (used for timeouts)
 *   follower.follow(path)  tell Pedro to drive a path (it then drives in follower.update())
 *
 * Every method makes a NEW command, so call it again each time you use it.
 *
 *   path(p)                   drive a path, ends when the robot has stopped at the end
 *   path(p, cmdA, cmdB)       ...with cmdA and cmdB running DURING the drive
 *   at(0.5, cmd)              (inside path) start cmd when the path is 50 % done
 *   after(1.2, cmd)           (inside path) start cmd 1.2 s after the path started
 *   pause(0.5)                wait 0.5 s
 *   step("name")              show "name" on telemetry as the current step
 */
public class AutoCommands {

    /** Name of the step running now, for telemetry. */
    public volatile String step = "-";

    private final Follower follower;
    private final SimpleHardware robot;
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final SensorThread sensors;

    // at() must only look at completion() once the NEW path has started AND the follower has
    // updated on it at least once - before that, completion() is still from the OLD path (100 %)
    private Path activePath = null;     // the path the follower was last told to follow
    private int loopCount = 0;
    private int followStartLoop = 0;    // loopCount when activePath started

    public AutoCommands(Follower follower, SimpleHardware robot, IntakeSubsystem intake,
                        ShooterSubsystem shooter, SensorThread sensors) {
        this.follower = follower;
        this.robot = robot;
        this.intake = intake;
        this.shooter = shooter;
        this.sensors = sensors;
    }

    /** Call once every loop, right after follower.update(). */
    public void countLoop() {
        loopCount++;
    }

    // ==================== DRIVING ====================

    /**
     * Drive a path. Any commands given start together with the path ("during").
     * Ends when the robot has stopped at the end AND the during-commands are done.
     */
    public Command path(Path p, Command... during) {
        Command drive = sequential(
                instant(() -> startFollowing(p)),
                // ends when the robot reaches the end of the path (or the timeout)
                waitUntil(follower::atParametricEnd).raceWith(pause(AUTO_PATH_TIMEOUT_S)),
                // the robot is at the end but still moving - let it stop there
                waitUntil(() -> !follower.isBusy()).raceWith(pause(AUTO_SETTLE_TIMEOUT_S))
        );
        if (during.length == 0) {
            return drive;
        }

        // drive + every during-command, all at the same time.
        // Each during-command first waits until THIS path has really started.
        Command[] all = new Command[during.length + 1];
        all[0] = drive;
        for (int i = 0; i < during.length; i++) {
            all[i + 1] = sequential(waitUntil(() -> activePath == p), during[i]);
        }
        return parallel(all);
    }

    private void startFollowing(Path p) {
        follower.follow(p);
        activePath = p;
        followStartLoop = loopCount;
    }

    /** Inside path(...): start cmd when the path is this far done (0.0 to 1.0). */
    public Command at(double fraction, Command cmd) {
        return sequential(
                // loopCount > followStartLoop: the follower has updated on the new path at least once
                waitUntil(() -> loopCount > followStartLoop && follower.completion() >= fraction),
                cmd
        );
    }

    /** Inside path(...): start cmd this many seconds after the path started. */
    public Command after(double seconds, Command cmd) {
        return sequential(pause(seconds), cmd);
    }

    /** Wait this many seconds. */
    public Command pause(double seconds) {
        return waitMs(seconds * 1000);
    }

    /** Show this name on telemetry as "Step". */
    public Command step(String name) {
        return instant(() -> step = name);
    }

    // ==================== INTAKE ====================

    /** Same as A in TeleOp: count to 0, flap closed, intake on. */
    public Command intakeOn() {
        return RobotCommands.intakeStart(intake, shooter);
    }

    /** Same as dpad left in TeleOp. */
    public Command intakeOff() {
        return RobotCommands.intakeStop(intake, shooter);
    }

    // ==================== SHOOTER ====================

    public Command spinUp() {
        return instant(() -> shooter.setFlywheel(Flywheel.ON));
    }

    /** Wait until the flywheel is at speed, or AUTO_SPINUP_TIMEOUT_S passes. */
    public Command waitForSpeed() {
        return waitUntil(shooter::atSpeed).raceWith(pause(AUTO_SPINUP_TIMEOUT_S));
    }

    /** Same as LB in TeleOp: start the shot (KICKBACK -> WAIT -> FEEDING). */
    public Command shootStart() {
        return RobotCommands.shootStart(intake, shooter, sensors);
    }

    /** Wait until the shot ends by itself (SHOOT_FLAP_CLOSE_S), or AUTO_SHOT_TIMEOUT_S passes. */
    public Command waitForShotDone() {
        return waitUntil(() -> !intake.isShooting()).raceWith(pause(AUTO_SHOT_TIMEOUT_S));
    }

    public Command stopShooting() {
        return RobotCommands.stopShooting(intake, shooter);
    }

    // ==================== SERVOS ====================

    public Command flapOpen() {
        return instant(() -> shooter.setFlap(Flap.OPEN));
    }

    public Command flapClose() {
        return instant(() -> shooter.setFlap(Flap.CLOSE));
    }

    /** servo2 down = dpad down in TeleOp. */
    public Command servo2Down() {
        return instant(() -> shooter.setServo2(Servo2.OPEN));
    }

    /** servo2 up = dpad up in TeleOp. */
    public Command servo2Up() {
        return instant(() -> shooter.setServo2(Servo2.CLOSE));
    }

    public Command turret(double position) {
        return instant(() -> robot.setTurret(position));
    }

    // ==================== EVERYTHING ====================

    /** Shooter off, shot ended, intake off, flap closed. */
    public Command stopAll() {
        return parallel(
                instant(() -> shooter.setFlywheel(Flywheel.OFF)),
                instant(() -> intake.setShot(Shot.IDLE)),
                instant(() -> intake.setIntake(Intake.OFF)),
                instant(() -> shooter.setFlap(Flap.CLOSE))
        );
    }
}
