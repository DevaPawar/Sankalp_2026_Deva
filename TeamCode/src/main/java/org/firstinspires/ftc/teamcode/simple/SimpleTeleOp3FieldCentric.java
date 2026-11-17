package org.firstinspires.ftc.teamcode.simple;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.RAMP_FULL_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_FLAP_CLOSE_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.StrafeSpeed;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.turnSpeed;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.simple.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.SensorThread;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Servo2;
import org.firstinspires.ftc.teamcode.simple.subsystems.TurretTracker;

/*
 * SIMPLE TELEOP 3 + TURRET TRACKING - exactly "Simple TeleOp 3 (Ramp Full)", but the turret
 * tracks the RED / BLUE hive (odometry only, shoot while moving) instead of sitting at TELE_TURRET_POS.
 * Tracking: simple/subsystems/TurretTracker, numbers: simple/TurretSettings ("TurretSettings").
 * Tune it first with "TEST: Turret Tracking".
 *
 * TURRET CONTROLS
 *   INIT: dpad right / left   RED / BLUE hive (pick before START)
 *   Gamepad 1 Y               tracking on / off (off = turret forward)
 *   Gamepad 1 left stick click  shoot while moving on / off
 *   Gamepad 2 Y               reset odometry to the alliance START pose (robot placed there)
 *
 * SIMPLE TELEOP 3 - same robot behaviour as "Final Command TeleOp 3 (Ramp Full)".
 *
 * HOW THE CODE IS SPLIT
 *   SimpleSettings      every number (tune on FTC Dashboard)
 *   SimpleHardware      every motor / servo / sensor
 *   ShooterSubsystem    flywheel, POLLEN / NECTAR mode, hood + adjust, flap, servo2
 *   IntakeSubsystem     intake + feeder, the LB shot steps
 *   SensorThread        reads the 3 beams + 2 limit switches very fast, on its own thread
 *   RobotCommands       what each button does (Ivy commands)
 *   this file           buttons, drive, turret, telemetry
 *
 * EVERY LOOP
 *   1. buttons    a button was pressed -> Scheduler.schedule(a command)
 *   2. Scheduler.execute()   runs the commands (they change subsystem states)
 *   3. periodic()            each subsystem turns its states into motor powers
 *   4. drive + turret + telemetry
 *
 * GAMEPAD 1
 *   Left stick          drive              Right stick       turn
 *   Right stick click   reset heading      Right bumper      field centric <-> robot centric
 *   A                   intake on / off    X (hold)          reverse intake + feeder
 *   Dpad left           stop intake        Dpad right        full speed feed, flap open
 *   B                   shooter on / off   BACK              POLLEN <-> NECTAR
 *   Left bumper         shoot / stop shot  Dpad up / down    servo2 close / open
 *
 * RAMP FULL: when b1 + b2 + b3 are all broken for RAMP_FULL_S while intaking, the sensor
 * thread stops the intake + feeder and turns the shooter on (ready for LB).
 */
@TeleOp(name = "Simple TeleOp 3 + Turret Tracking + Field Centrix", group = "Simple")
public class SimpleTeleOp3FieldCentric extends OpMode {

    private final SimpleHardware robot = new SimpleHardware();
    private Follower follower;               // Pedro Pathing: drive + robot position
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private SensorThread sensors;

    // drive
    private boolean fieldCentric = true;
    private double headingOffset = 0;        // the heading that counts as "forward" (radians)

    // turret (tracks the hive)
    private TurretTracker turret;

    // timing
    private final ElapsedTime loopTimer = new ElapsedTime();

    // motor currents - a slow read, so only every 100 ms
    private static final String[] MOTOR_NAMES = {"fl", "fr", "bl", "br", "intake", "feeder", "shooter1", "shooter2"};
    private final DcMotorEx[] currentMotors = new DcMotorEx[MOTOR_NAMES.length];
    private final double[] motorAmps = new double[MOTOR_NAMES.length];
    private final ElapsedTime currentTimer = new ElapsedTime();

    // ==================== INIT ====================

    @Override
    public void init() {
        Scheduler.reset();   // clear commands left over from the last OpMode

        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        shooter = new ShooterSubsystem(robot);
        intake = new IntakeSubsystem(robot, shooter);
        sensors = new SensorThread(robot, intake, shooter);
        turret = new TurretTracker(robot.turret1, robot.turret2);
        turret.forward();

        // bulk reads: read all encoders / sensors of a hub in one go (much faster)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            currentMotors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }

        telemetry.addLine("Simple TeleOp 3 + Turret Tracking ready - POLLEN");
        telemetry.update();
    }

    /** Pick the alliance before START (dpad right = RED, left = BLUE). */
    @Override
    public void init_loop() {
        if (gamepad1.dpad_right) TurretSettings.RED = true;
        if (gamepad1.dpad_left) TurretSettings.RED = false;
        Pose start = TurretTracker.initialPose();
        telemetry.addLine("dpad right = RED, dpad left = BLUE");
        telemetry.addData("Alliance", TurretSettings.RED ? "RED" : "BLUE");
        telemetry.addData("Start pose (x, y, deg)", "%.1f, %.1f, %.1f",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.update();
    }

    // ==================== START ====================

    @Override
    public void start() {
        // alliance is final now -> odometry starts at the auto's end pose or the alliance START pose
        follower.setPose(TurretTracker.initialPose());
        turret.resetVelocity();

        Scheduler.schedule(RobotCommands.startPositions(intake, shooter));
        sensors.start();
        loopTimer.reset();
    }

    // ==================== LOOP ====================

    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        checkButtons();          // 1. buttons -> commands
        Scheduler.execute();     // 2. run the commands
        shooter.periodic();      // 3. states -> motor powers
        intake.periodic();
        drive();                 // 4. (follower.update() -> new pose)
        turret.update(follower.pose(), loopMs / 1000.0);

        showTelemetry(loopMs);
    }

    // ==================== STOP ====================

    @Override
    public void stop() {
        if (sensors != null) sensors.stop();
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (follower != null) follower.stop();
        Scheduler.reset();
    }

    // ==================== BUTTONS ====================
    // xWasPressed() is true only in the ONE loop right after the button goes down,
    // so holding a button does not repeat the command.

    private void checkButtons() {
        // drive
        if (gamepad1.rightBumperWasPressed()) {
            fieldCentric = !fieldCentric;
        }
        if (gamepad1.rightStickButtonWasPressed()) {
            headingOffset = follower.pose().heading();
        }

        // turret
        if (gamepad1.yWasPressed()) {
            turret.tracking = !turret.tracking;
        }
        if (gamepad1.leftStickButtonWasPressed()) {
            TurretSettings.SHOOT_ON_MOVE = !TurretSettings.SHOOT_ON_MOVE;
        }
        if (gamepad2.yWasPressed()) {
            follower.setPose(TurretTracker.startPose());
            turret.resetVelocity();
        }

        // intake
        if (gamepad1.aWasPressed()) {
            Scheduler.schedule(RobotCommands.intakeToggle(intake, shooter));
        }
        if (gamepad1.xWasPressed()) {
            Scheduler.schedule(RobotCommands.reverseStart(intake));
        }
        if (gamepad1.xWasReleased()) {
            Scheduler.schedule(RobotCommands.reverseStop(intake));
        }
        if (gamepad1.dpadLeftWasPressed()) {
            Scheduler.schedule(RobotCommands.intakeStop(intake, shooter));
        }
        if (gamepad1.dpadRightWasPressed()) {
            Scheduler.schedule(RobotCommands.fullSpeed(intake, shooter));
        }

        // shooter
        if (gamepad1.bWasPressed()) {
            Scheduler.schedule(RobotCommands.shooterToggle(intake, shooter));
        }
        if (gamepad1.backWasPressed()) {
            Scheduler.schedule(RobotCommands.modeToggle(shooter));
        }
        if (gamepad1.leftBumperWasPressed()) {
            Scheduler.schedule(RobotCommands.shoot(intake, shooter, sensors));
        }

        // servo26767676767
        if (gamepad1.dpadUpWasPressed()) {
            Scheduler.schedule(RobotCommands.servo2(shooter, Servo2.CLOSE));
        }
        if (gamepad1.dpadDownWasPressed()) {
            Scheduler.schedule(RobotCommands.servo2(shooter, Servo2.OPEN));
        }
    }

    // ==================== DRIVE ====================

    private void drive() {
        // our sticks: forward +, strafe right +, turn right +
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(gamepad1.left_stick_x) * StrafeSpeed;
        double turn = deadzone(gamepad1.right_stick_x) * turnSpeed;

        double heading = 0;   // robot centric: heading 0
        if (fieldCentric) {
            heading = follower.pose().heading() - headingOffset;
        }

        // Pedro wants: strafe LEFT + and turn COUNTER-clockwise +, so strafe and turn are flipped
        follower.manual(ManualDrive.fieldCentric(forward, -strafe, -turn, heading));
        follower.update();
    }

    private static double deadzone(double value) {
        if (Math.abs(value) < 0.05) return 0;
        return value;
    }

    // ==================== TELEMETRY ====================

    private void showTelemetry(double loopMs) {
        readMotorCurrents();

        telemetry.addData("Loop time (ms)", "%.1f", loopMs);

        // shooter
        String speedNote = "";
        if (shooter.isOn()) {
            speedNote = shooter.atSpeed() ? " - AT SPEED" : " - spinning up";
        }
        telemetry.addData("MODE", shooter.mode);
        telemetry.addData("SHOOTER (B)", shooter.flywheel + speedNote);
        telemetry.addData("target / velocity", "%.0f / %.0f", shooter.target, shooter.velocity);
        telemetry.addData("power 1 / power 2", "%.3f / %.3f", shooter.power1, shooter.power2);
        telemetry.addData("SHOT (LB)", shotText());

        // beams (live, from the sensor thread)
        telemetry.addData("B1 / B2 / B3", "%s / %s / %s",
                beamText(sensors.b1Broken), beamText(sensors.b2Broken), beamText(sensors.b3Broken));
        telemetry.addData("RAMP FULL", rampText());

        // intake
        String intakeText = intake.reversing ? "REVERSE (X)" : intake.intake.toString();
        telemetry.addData("INTAKE", "%s  (%.2f)", intakeText, intake.intakePower);
        telemetry.addData("Feeder", "%.2f", intake.feederPower);

        // currents
        telemetry.addData("Current (A) drive fl / fr / bl / br", "%.2f / %.2f / %.2f / %.2f",
                motorAmps[0], motorAmps[1], motorAmps[2], motorAmps[3]);
        telemetry.addData("Current (A) intake / feeder", "%.2f / %.2f", motorAmps[4], motorAmps[5]);
        telemetry.addData("Current (A) shooter1 / shooter2", "%.2f / %.2f", motorAmps[6], motorAmps[7]);

        // servos + limit switches
        telemetry.addData("FLAP / SERVO2", "%s / %s", shooter.flap, shooter.servo2);
        telemetry.addData("Limit 1 / 2", "%s / %s %s",
                sensors.limit1Pressed ? "PRESSED" : "released",
                sensors.limit2Pressed ? "PRESSED" : "released",
                sensors.nectarAtSwitch ? "(NECTAR on switches)" : "");
        turret.addTelemetry(telemetry);

        // drive
        telemetry.addData("DRIVE (RB)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("Heading", "%.1f",
                Math.toDegrees(Angle.normalizeSigned(follower.pose().heading() - headingOffset)));
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Sensor thread (Hz)", "%.0f", sensors.hz);
        telemetry.update();

        sendDashboardGraphs(loopMs);
    }

    private String shotText() {
        if (!intake.isShooting()) return "IDLE";
        if (SHOOT_FLAP_CLOSE_S <= 0) return intake.shot.toString();
        double left = Math.max(0, SHOOT_FLAP_CLOSE_S - intake.shotSeconds());
        return String.format("%s  (flap closes in %.1f s)", intake.shot, left);
    }

    private String rampText() {
        if (sensors.rampFired) return "FULL - intake off, shooter on";
        if (sensors.allBroken) {
            return String.format("all 3 broken %.2f / %.2f s", sensors.allBrokenSeconds(), RAMP_FULL_S);
        }
        return "waiting";
    }

    private static String beamText(boolean broken) {
        return broken ? "BROKEN" : "clear";
    }

    private void readMotorCurrents() {
        if (currentTimer.milliseconds() < 100) return;
        currentTimer.reset();
        for (int i = 0; i < currentMotors.length; i++) {
            motorAmps[i] = currentMotors[i].getCurrent(CurrentUnit.AMPS);
        }
    }

    /** Numbers for FTC Dashboard graphs (true / false is sent as 1 / 0 so it can be graphed). */
    private void sendDashboardGraphs(double loopMs) {
        TelemetryPacket packet = new TelemetryPacket();

        packet.put("shooter target", shooter.target);
        packet.put("shooter velocity", shooter.velocity);
        packet.put("shooter error", shooter.target - shooter.velocity);
        packet.put("shooter1 velocity", shooter.v1);
        packet.put("shooter2 velocity", shooter.v2);
        packet.put("shooter1 power", shooter.power1);
        packet.put("shooter2 power", shooter.power2);
        packet.put("shooter1 P term", shooter.pidf1().pTerm);
        packet.put("shooter2 P term", shooter.pidf2().pTerm);
        packet.put("battery voltage", shooter.voltage);

        packet.put("shot state", intake.shot.ordinal());   // 0 IDLE, 1 KICKBACK, 2 WAIT, 3 FEEDING, 4 PAUSED
        packet.put("shot time (s)", intake.shotSeconds());
        packet.put("flap open", shooter.flap == ShooterSubsystem.Flap.OPEN ? 1 : 0);
        packet.put("nectar mode", shooter.mode == ShooterSubsystem.Mode.NECTAR ? 1 : 0);
        packet.put("nectar at switch", sensors.nectarAtSwitch ? 1 : 0);
        packet.put("limit 1", sensors.limit1Pressed ? 1 : 0);
        packet.put("limit 2", sensors.limit2Pressed ? 1 : 0);

        packet.put("b1", sensors.b1Broken ? 1 : 0);
        packet.put("b2", sensors.b2Broken ? 1 : 0);
        packet.put("b3", sensors.b3Broken ? 1 : 0);
        packet.put("ramp full", sensors.rampFired ? 1 : 0);

        packet.put("intake power", intake.intakePower);
        packet.put("feeder power", intake.feederPower);
        packet.put("adjust position", robot.adjust.getPosition());

        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            packet.put("current " + MOTOR_NAMES[i], motorAmps[i]);
        }

        packet.put("turret servo", turret.pos);
        packet.put("turret angle", turret.turretDeg);
        packet.put("turret distance", turret.distance);

        packet.put("loop ms", loopMs);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
}
