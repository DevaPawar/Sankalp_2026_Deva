package org.firstinspires.ftc.teamcode.simple;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.RAMP_FULL_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_FLAP_CLOSE_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.StrafeSpeed;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.TELE_TURRET_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.turnSpeed;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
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
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem.Intake;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem.Shot;
import org.firstinspires.ftc.teamcode.simple.subsystems.SensorThread;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flap;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flywheel;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Mode;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Servo2;

/*
 * SIMPLE TELEOP 4 - "Simple TeleOp 3 (Ramp Full)" + the new flap + current monitor.
 * TeleOp 3, RobotCommands and the autos are NOT changed - the differences live in this file only.
 *
 * CHANGES FROM TELEOP 3
 *   1. New flap mechanism: OPEN = balls can feed into the shooter, CLOSE = feeder is blocked.
 *      (values: SimpleSettings.flapOpen / flapClose)
 *      - START: flap CLOSED (TeleOp 3's RobotCommands.startPositions opens it)
 *      - B (shooter on / off) also closes the flap (TeleOp 3 left it open if B ended a shot)
 *   2. Current monitor for all 8 motors (live + peak amps), chosen in INIT only:
 *      INIT: gamepad 1 Y   current monitor ON / OFF   (locked after START)
 *      OFF = no current reads at all (they are slow hub reads), no current telemetry.
 *      ON  = read every CURRENT_READ_MS, Driver Station + Dashboard graphs.
 *      Gamepad 2 A (during the match)   reset the peak currents
 *   3. Drive mode chosen in INIT ONLY: gamepad 1 X   field centric <-> robot centric
 *      (default FIELD centric). It can not be changed during the match.
 *   4. Right bumper = intake on / off (same as A). BACK = everything off (same state as START).
 *      POLLEN <-> NECTAR is now only switched automatically by the limit switches (SensorThread).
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
 *   Right stick click   reset heading      Right bumper      intake on / off
 *   A                   intake on / off    X (hold)          reverse intake + feeder
 *   Dpad left           stop intake        Dpad right        full speed feed, flap open
 *   B                   shooter on / off + flap close       BACK   EVERYTHING OFF
 *   Left bumper         shoot / stop shot  Dpad up / down    servo2 close / open
 *
 * RAMP FULL: when b1 + b2 + b3 are all broken for RAMP_FULL_S while intaking, the sensor
 * thread stops the intake + feeder and turns the shooter on (ready for LB).
 */
@TeleOp(name = "Simple TeleOp 4 (Ramp Full)", group = "Simple")
public class SimpleTeleOp4 extends OpMode {

    private final SimpleHardware robot = new SimpleHardware();
    private Follower follower;               // Pedro Pathing: drive + robot position
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private SensorThread sensors;

    // drive
    private boolean fieldCentric = true;     // default FIELD centric, change in INIT with gamepad 1 X
    private double headingOffset = 0;        // the heading that counts as "forward" (radians)

    // turret (held still)
    private double turretSentPos = Double.NaN;   // NaN = not sent yet

    // timing
    private final ElapsedTime loopTimer = new ElapsedTime();

    // motor currents - a slow read (one hub call per motor), so only every CURRENT_READ_MS
    // and only when the monitor was switched ON in INIT
    private static final double CURRENT_READ_MS = 100;
    private static final String[] MOTOR_NAMES = {"fl", "fr", "bl", "br", "intake", "feeder", "shooter1", "shooter2"};
    private final DcMotorEx[] currentMotors = new DcMotorEx[MOTOR_NAMES.length];
    private final double[] motorAmps = new double[MOTOR_NAMES.length];
    private final double[] motorPeakAmps = new double[MOTOR_NAMES.length];
    private double totalAmps = 0, totalPeakAmps = 0;
    private final ElapsedTime currentTimer = new ElapsedTime();
    private boolean currentMonitor = false;   // gamepad 1 Y in INIT only

    // ==================== INIT ====================

    @Override
    public void init() {
        Scheduler.reset();   // clear commands left over from the last OpMode

        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        shooter = new ShooterSubsystem(robot);
        intake = new IntakeSubsystem(robot, shooter);
        sensors = new SensorThread(robot, intake, shooter);

        // bulk reads: read all encoders / sensors of a hub in one go (much faster)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            currentMotors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }

        telemetry.addLine("Simple TeleOp 4 ready - POLLEN");
        telemetry.update();
    }

    /**
     * INIT: gamepad 1 Y = current monitor on / off (INIT only),
     *       gamepad 1 X = field centric / robot centric (INIT only, default field centric).
     */
    @Override
    public void init_loop() {
        if (gamepad1.yWasPressed()) {
            currentMonitor = !currentMonitor;
        }
        if (gamepad1.xWasPressed()) {
            fieldCentric = !fieldCentric;
        }
        telemetry.addLine("Simple TeleOp 4 ready - POLLEN");
        telemetry.addData("DRIVE (GP1 X)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("CURRENT MONITOR (GP1 Y)", currentMonitor ? "ON" : "OFF");
        telemetry.addLine("Drive mode + current monitor can only be changed now, in INIT");
        if (fieldCentric) {
            telemetry.addLine("Field centric: point the robot 'forward' (away from drivers) before START");
        }
        telemetry.update();
    }

    // ==================== START ====================

    @Override
    public void start() {
        Scheduler.schedule(startPositions());
        sensors.start();
        loopTimer.reset();
        currentTimer.reset();
    }

    // ==================== TELEOP 4 COMMANDS (flap fixes) ====================

    /** Like RobotCommands.startPositions, but the flap starts CLOSED (feeder blocked). */
    private Command startPositions() {
        return parallel(
                instant(() -> shooter.setFlywheel(Flywheel.OFF)),
                instant(() -> shooter.setFlap(Flap.CLOSE)),
                instant(() -> shooter.setServo2(Servo2.CLOSE)),
                instant(() -> shooter.forceMode(Mode.POLLEN)),
                instant(() -> intake.setIntake(Intake.OFF)),
                instant(() -> intake.setShot(Shot.IDLE))
        );
    }

    /** BACK: everything back to the START state (shooter off, shot ended, intake off, no reverse, flap + servo2 closed, POLLEN). */
    private Command allOff() {
        return parallel(
                startPositions(),
                instant(intake::stopReverse)
        );
    }

    /** B: RobotCommands.shooterToggle + flap CLOSED (the shot and intake are stopped anyway). */
    private Command shooterToggle() {
        return parallel(
                RobotCommands.shooterToggle(intake, shooter),
                instant(() -> shooter.setFlap(Flap.CLOSE))
        );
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
        holdTurret();            // 4.
        drive();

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
        // drive (field / robot centric is chosen in INIT only - gamepad 1 X)
        if (gamepad1.rightStickButtonWasPressed()) {
            headingOffset = follower.pose().heading();
        }

        // intake: RB (TeleOp 4) and A both toggle it
        if (gamepad1.rightBumperWasPressed() || gamepad1.aWasPressed()) {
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
            Scheduler.schedule(shooterToggle());   // TeleOp 4: also closes the flap
        }
        if (gamepad1.backWasPressed()) {
            Scheduler.schedule(allOff());          // TeleOp 4: everything off, same as START
        }
        if (gamepad1.leftBumperWasPressed()) {
            Scheduler.schedule(RobotCommands.shoot(intake, shooter, sensors));
        }

        // servo2
        if (gamepad1.dpadUpWasPressed()) {
            Scheduler.schedule(RobotCommands.servo2(shooter, Servo2.CLOSE));
        }
        if (gamepad1.dpadDownWasPressed()) {
            Scheduler.schedule(RobotCommands.servo2(shooter, Servo2.OPEN));
        }

        // current monitor: reset the peaks
        if (currentMonitor && gamepad2.aWasPressed()) {
            resetPeakCurrents();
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

    /** Turret stays at TELE_TURRET_POS. Only sent again when the value changes on the Dashboard. */
    private void holdTurret() {
        if (TELE_TURRET_POS == turretSentPos) return;
        robot.setTurret(TELE_TURRET_POS);
        turretSentPos = TELE_TURRET_POS;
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

        // currents (only when the monitor is ON)
        if (currentMonitor) {
            telemetry.addLine("---- CURRENT (A): live / peak   (GP2 A = reset peaks) ----");
            for (int i = 0; i < MOTOR_NAMES.length; i++) {
                telemetry.addData(MOTOR_NAMES[i], "%5.2f / %5.2f", motorAmps[i], motorPeakAmps[i]);
            }
            telemetry.addData("TOTAL", "%5.2f / %5.2f", totalAmps, totalPeakAmps);
        }

        // servos + limit switches
        telemetry.addData("FLAP / SERVO2", "%s / %s", shooter.flap, shooter.servo2);
        telemetry.addData("Limit 1 / 2", "%s / %s %s",
                sensors.limit1Pressed ? "PRESSED" : "released",
                sensors.limit2Pressed ? "PRESSED" : "released",
                sensors.nectarAtSwitch ? "(NECTAR on switches)" : "");
        telemetry.addData("Turret pos", "%.3f", turretSentPos);

        // drive
        telemetry.addData("DRIVE (set in INIT)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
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
        if (!currentMonitor) return;                          // OFF: no slow hub reads at all
        if (currentTimer.milliseconds() < CURRENT_READ_MS) return;
        currentTimer.reset();
        totalAmps = 0;
        for (int i = 0; i < currentMotors.length; i++) {
            motorAmps[i] = currentMotors[i].getCurrent(CurrentUnit.AMPS);
            motorPeakAmps[i] = Math.max(motorPeakAmps[i], motorAmps[i]);
            totalAmps += motorAmps[i];
        }
        totalPeakAmps = Math.max(totalPeakAmps, totalAmps);
    }

    private void resetPeakCurrents() {
        for (int i = 0; i < motorPeakAmps.length; i++) motorPeakAmps[i] = 0;
        totalPeakAmps = 0;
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

        if (currentMonitor) {
            for (int i = 0; i < MOTOR_NAMES.length; i++) {
                packet.put("current " + MOTOR_NAMES[i], motorAmps[i]);
            }
            packet.put("current total", totalAmps);
        }

        packet.put("loop ms", loopMs);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
}
