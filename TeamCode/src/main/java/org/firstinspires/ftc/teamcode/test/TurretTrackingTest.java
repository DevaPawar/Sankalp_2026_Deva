package org.firstinspires.ftc.teamcode.test;

import static org.firstinspires.ftc.teamcode.simple.TurretSettings.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.simple.subsystems.TurretTracker;

/*
 * TEST: Turret Tracking - only the turret + drive, to tune TurretTracker on its own.
 * Same tracker as "Simple TeleOp 3 + Turret Tracking". All numbers: simple/TurretSettings.
 *
 * Gamepad 1
 *   A                 - tracking ON / OFF (OFF = turret forward)
 *   B                 - shoot while moving ON / OFF
 *   dpad right / left - RED / BLUE hive
 *   Y                 - reset odometry to the alliance START pose (place the robot there first)
 *   sticks            - drive (field centric) / turn
 *   right stick click - reset field-centric forward (odometry untouched)
 *
 * TUNING ORDER
 *   1. A off: turret must face robot forward -> TURRET_FORWARD_POS.
 *   2. Put the hive 90 deg to the robot's left: turret must point left. Wrong way -> TURRET_REVERSED.
 *      Over / under 90 -> TURRET_RANGE_DEG.
 *   3. B off, drive / turn around: turret stays on the hive. Always a bit off -> AIM_TRIM_DEG.
 *      Off only when turning in place -> TURRET_OFFSET_X / Y. Lags on fast turns -> LOOKAHEAD_S.
 *   4. B on, strafe past the hive while shooting. Balls land behind the motion -> raise FLIGHT_TIME_S,
 *      ahead -> lower it. Then FLIGHT_TIME_PER_INCH if near / far shots differ.
 */
@TeleOp(name = "TEST: Turret Tracking", group = "Test")
public class TurretTrackingTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        TurretTracker turret = new TurretTracker(
                hardwareMap.get(Servo.class, "turret1"), hardwareMap.get(Servo.class, "turret2"));
        Follower follower = Constants.create(hardwareMap);
        turret.forward();

        while (opModeInInit()) {
            if (gamepad1.dpad_right) RED = true;
            if (gamepad1.dpad_left) RED = false;
            follower.update();
            telemetry.addLine("Keep the robot still (IMU). dpad right = RED, left = BLUE");
            telemetry.addData("Alliance", RED ? "RED" : "BLUE");
            telemetry.addData("Start pose (x, y, deg)", fmt(TurretTracker.initialPose()));
            telemetry.update();
        }
        if (isStopRequested()) return;

        // alliance is final now -> set the start pose
        follower.setPose(TurretTracker.initialPose());
        follower.update();
        double driveForward = follower.pose().heading();
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            // ---------- buttons ----------
            if (gamepad1.aWasPressed()) turret.tracking = !turret.tracking;
            if (gamepad1.bWasPressed()) SHOOT_ON_MOVE = !SHOOT_ON_MOVE;
            if (gamepad1.dpad_right) RED = true;
            if (gamepad1.dpad_left) RED = false;
            if (gamepad1.yWasPressed()) {
                follower.setPose(TurretTracker.startPose());
                turret.resetVelocity();
            }
            if (gamepad1.rightStickButtonWasPressed()) driveForward = follower.pose().heading();

            // ---------- drive (Pedro: forward +, left +, counter-clockwise +) ----------
            double fwd = deadzone(-gamepad1.left_stick_y) * DRIVE_SPEED;
            double left = -deadzone(gamepad1.left_stick_x) * DRIVE_SPEED;
            double turn = -deadzone(gamepad1.right_stick_x) * TURN_SPEED;
            follower.manual(ManualDrive.fieldCentric(fwd, left, turn, follower.pose().heading() - driveForward));
            follower.update();

            // ---------- turret ----------
            Pose pose = follower.pose();
            turret.update(pose, dt);

            // ---------- telemetry ----------
            telemetry.addData("Pose (x, y, deg)", fmt(pose));
            turret.addTelemetry(telemetry);
            telemetry.addData("Loop (ms)", "%.1f", dt * 1000);
            telemetry.addLine("A track | B shoot on move | dpad R/L red/blue | Y reset pose");
            telemetry.update();
        }

        follower.stop();
    }

    private static String fmt(Pose p) {
        return String.format("%.1f, %.1f, %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private static double deadzone(double v) {
        return Math.abs(v) < 0.05 ? 0.0 : v;
    }
}
