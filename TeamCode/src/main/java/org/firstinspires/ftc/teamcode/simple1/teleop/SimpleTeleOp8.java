package org.firstinspires.ftc.teamcode.simple1.teleop;

import static org.firstinspires.ftc.teamcode.simple1.Globals.ALL_BROKEN_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.AUTO_NEXT_CYCLE;
import static org.firstinspires.ftc.teamcode.simple1.Globals.CLEAR_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOT_MAX_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.STRAFE_SPEED;
import static org.firstinspires.ftc.teamcode.simple1.Globals.TURN_SPEED;
import static org.firstinspires.ftc.teamcode.simple1.Globals.TURRET7_POS;
import static org.firstinspires.ftc.teamcode.simple1.sequences.InitSequence.initSequence;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.simple1.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem8;
import org.firstinspires.ftc.teamcode.simple1.hardware.VelocityFFController;
import org.firstinspires.ftc.teamcode.simple1.Globals;
import org.firstinspires.ftc.teamcode.simple1.util.RunLogger;

import java.util.Locale;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_1_kS;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_1_kV;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_1_kP;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_1_kD;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_2_kS;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_2_kV;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_2_kP;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER8_2_kD;

/*
 * ============================== SIMPLE TELEOP 8 (CYCLES, kS kV kP kD) ==============================
 *
 * = "Simple TeleOp 7 (Cycles, hub PIDF)" with ONLY the flywheel controller swapped:
 *   ShooterSubsystem8 - each flywheel has its own VelocityFFController
 *     power = [kS*sign(target) + kV*target + kP*error - kD*dVel/dt] * (NOMINAL_V / battery V), + BOOST
 *   shooter1 / shooter2 = 2 different flywheels -> Globals SHOOTER8_1_* / SHOOTER8_2_*.
 *   TeleOp 7 keeps its hub PIDF.
 *
 * TUNING ORDER (each shooter on its own, Dashboard "Globals", graph: shooterN target vel /
 * actual vel / power x1000 / boosting). Start: BOOST_ENABLED = false, kP = 0, kD = 0.
 *   1. kS: kV = 0, shooter ON (B), raise kS until the wheel JUST starts to turn, then back off a little.
 *   2. kV: raise kV until "actual" sits on "target" with kP = 0. "kV estimate" shows the value that
 *      would hold the current speed - check at 2-3 VELOCITY values (e.g. 1000 / 1200 / 1400), it
 *      should stay about the same. Use the average.
 *   3. kP: raise until actual snaps back to target after a change, stop before it oscillates
 *      (typical 0.001 - 0.01).
 *   4. kD: only if it overshoots / rings. Small (0.00001 - 0.0001).
 *   5. BOOST_ENABLED = true, run real cycles (RB ... LB). Watch "last drop" and "recovery ms".
 *      Lower BOOST_ENTER = reacts sooner, raise BOOST_EXIT if it overshoots after boosting.
 *   Dashboard changes are LOST on restart - type the final numbers into Globals.java.
 *
 * Also copied from TeleOp 7:
 *   Shooting step feeds SLOW: INTAKE.SLOW / FEEDER.SLOW (SLOW_INTAKE_POWER / SLOW_FEEDER_POWER = 0.5).
 *   Turret at TURRET7_POS (0.5), sent once - not every loop.
 * TeleOp 6 / 7 are not changed by any of this. POLLEN only, no limit switches.
 *
 * THE CYCLE
 *   INTAKING  (RB, or auto after a shot)  flap CLOSED, intake ON, feeder ON
 *     b2 broken                         -> LOADING: intake + feeder keep running, shooter ON (first cycle)
 *   LOADING
 *     b2 + b3 broken                    -> feeder OFF (intake keeps running; feeder ON again if b2 / b3 clears)
 *     b1 + b2 + b3 + b4 broken ALL_BROKEN_S -> FULL: intake + feeder OFF
 *   FULL / LOADING / INTAKING
 *     LB (shooter must be ON)           -> SHOOTING: flap OPEN, after FEED_DELAY_S intake + feeder SLOW (0.5)
 *   SHOOTING
 *     all 4 beams clear CLEAR_S (or SHOT_MAX_S) -> INTAKING again (AUTO_NEXT_CYCLE) or IDLE
 *   All timings + powers: Globals (Dashboard "Globals").
 *
 * ---------------------------------- INIT (gamepad 1) ----------------------------------
 *   BACK   init sequence (everything OFF, flap + servo2 CLOSED, hood / turret set). Runs at START if skipped.
 *   X      field centric <-> robot centric   (default FIELD centric)
 *   Y      current monitor ON / OFF          (default OFF)
 *
 * ---------------------------------- GAMEPAD 1 ----------------------------------
 *   Left stick drive, right stick x turn, right stick click = reset yaw (field centric forward)
 *   RB      start a cycle / stop it          LB      shoot (shooter ON) / stop the shot
 *   X hold  eject: reverse intake + feeder, flap OPEN (back to the cycle's flap on release)
 *                                            B       shooter ON / OFF
 *   BACK    everything OFF (init sequence)   Dpad left  stop (IDLE)   Dpad right  purge
 *   Dpad up / down   servo2 close / open
 *
 * ---------------------------------- GAMEPAD 2 ----------------------------------
 *   A       reset peak currents (current monitor ON)
 */
@TeleOp(name = "Simple TeleOp 8 (Cycles, kS kV kP kD)", group = "simple1")
public class SimpleTeleOp8 extends CommandOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();

    IntakeSubsystem intakeSS;
    ShooterSubsystem8 shooterSS;

    public Follower follower;

    private Gamepad currentGamepad1;
    private Gamepad currentGamepad2;
    private Gamepad previousGamepad1;
    private Gamepad previousGamepad2;

    private final Pose startPose = new Pose(0, 0, 0);

    public enum Cycle { IDLE, INTAKING, LOADING, FULL, SHOOTING, PURGE }

    private Cycle cycle = Cycle.IDLE;
    private int cycleCount = 0;
    private boolean shooterOn = false;
    private boolean fieldCentric = false;
    private boolean currentMonitor = false;
    private boolean initDone = false;
    private boolean firstLoop = true;
    private double turretSentPos = Double.NaN;   // turret is sent once (and again only if TURRET7_POS changes)
    private double dip1 = Double.MAX_VALUE, dip2 = Double.MAX_VALUE;   // shot dip (tuning)
    private boolean wasShooting = false;
    private String lbNote = "";

    private boolean b1, b2, b3, b4;

    // ---------------- run log (INIT: gamepad 1 A, default ON) -> /sdcard/FIRST/logs/teleop8_*.csv ----------------
    private boolean logEnabled = false;
    private RunLogger log = null;
    private String lastParams = "";
    private boolean lastBoost1 = false, lastBoost2 = false;
    private int lastShots1 = 0, lastShots2 = 0;
    private int paramCheckLoops = 0;

    private boolean lastAppliedShooterOn = false;
    private IntakeSubsystem.INTAKE lastAppliedIntake = null;
    private IntakeSubsystem.FEEDER lastAppliedFeeder = null;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime allBrokenTimer = new ElapsedTime();
    private final ElapsedTime allClearTimer = new ElapsedTime();
    private boolean allBrokenLast = false, allClearLast = false;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;
    private double maxLoopMs = 0;

    // ---------------- current monitor ----------------
    private static final double CURRENT_READ_MS = 100;
    private static final String[] MOTOR_NAMES = {"fl", "fr", "bl", "br", "intake", "feeder", "shooter1", "shooter2"};
    private final DcMotorEx[] currentMotors = new DcMotorEx[MOTOR_NAMES.length];
    private final double[] motorAmps = new double[MOTOR_NAMES.length];
    private final double[] motorPeakAmps = new double[MOTOR_NAMES.length];
    private double totalAmps = 0, totalPeakAmps = 0;
    private final ElapsedTime currentTimer = new ElapsedTime();

    @Override
    public void initialize() {

        CommandScheduler.getInstance().reset();

        currentGamepad1 = new Gamepad();
        currentGamepad2 = new Gamepad();
        previousGamepad1 = new Gamepad();
        previousGamepad2 = new Gamepad();

        robot.init(hardwareMap);                     // bulk caching MANUAL
        intakeSS = new IntakeSubsystem(robot);       // SubsystemBase registers itself (periodic runs)
        shooterSS = new ShooterSubsystem8(robot);   // kS + kV + kP + kD flywheels

        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            currentMotors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        while (opModeInInit()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();

            previousGamepad1.copy(currentGamepad1);
            previousGamepad2.copy(currentGamepad2);
            currentGamepad1.copy(gamepad1);
            currentGamepad2.copy(gamepad2);

            if (currentGamepad1.back && !previousGamepad1.back) {
                schedule(initSequence(intakeSS, shooterSS));
                initDone = true;
            }
            if (currentGamepad1.x && !previousGamepad1.x) {
                fieldCentric = !fieldCentric;
            }
            if (currentGamepad1.y && !previousGamepad1.y) {
                currentMonitor = !currentMonitor;
            }
            if (currentGamepad1.a && !previousGamepad1.a) {
                logEnabled = !logEnabled;
            }

            telemetry.addLine("Simple TeleOp 8 (Cycles, kS kV kP kD) - POLLEN only");
            telemetry.addData("Init sequence (BACK)", initDone ? "Initialized" : "not yet (runs at START)");
            telemetry.addData("Drive (X)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
            telemetry.addData("Current monitor (Y)", currentMonitor ? "ON" : "OFF");
            telemetry.addData("Run log (A)", logEnabled ? "ON -> /sdcard/FIRST/logs/teleop8_*.csv" : "OFF");
            if (fieldCentric) {
                telemetry.addLine("Field centric: point the robot 'forward' (away from drivers) before START");
            }
            telemetry.update();
        }
    }

    @Override
    public void run() {

        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        if (!firstLoop && loopMs > maxLoopMs) {   // the first loop is always slow - not counted
            maxLoopMs = loopMs;
        }

        // ---------------- First loop after START ----------------
        if (firstLoop) {
            firstLoop = false;
            if (!initDone) {
                schedule(initSequence(intakeSS, shooterSS));
                initDone = true;
            }
            currentTimer.reset();
            if (logEnabled) startLog();
        }

        robot.clearBulkCache();
        CommandScheduler.getInstance().run();   // subsystem periodic(): flywheel PIDF, intake / feeder powers

        // ---------------- Hood / adjust every loop, turret only when TURRET7_POS changes ----------------
        shooterSS.updateState(ShooterSubsystem.HOOD.POLLEN);
        if (TURRET7_POS != turretSentPos) {
            shooterSS.updateState(ShooterSubsystem.TURRET.TELE);   // ShooterSubsystem8 -> TURRET7_POS
            turretSentPos = TURRET7_POS;
        }

        previousGamepad1.copy(currentGamepad1);
        previousGamepad2.copy(currentGamepad2);
        currentGamepad1.copy(gamepad1);
        currentGamepad2.copy(gamepad2);

        // ---------------- Beams ----------------
        b1 = robot.isB1Broken();
        b2 = robot.isB2Broken();
        b3 = robot.isB3Broken();
        b4 = robot.isB4Broken();

        // ---------------- Drive ----------------
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(gamepad1.left_stick_x) * STRAFE_SPEED;
        double turn = deadzone(gamepad1.right_stick_x) * TURN_SPEED;
        double heading = fieldCentric ? follower.pose().heading() : 0;
        // Pedro wants: strafe LEFT + and turn COUNTER-clockwise +, so strafe and turn are flipped
        follower.manual(ManualDrive.fieldCentric(forward, -strafe, -turn, heading));
        follower.update();

        if (currentGamepad1.right_stick_button && !previousGamepad1.right_stick_button) {
            resetYaw();
        }

        // ---------------- Everything off ----------------
        if (currentGamepad1.back && !previousGamepad1.back) {
            logEvent("BTN BACK everything off");
            shooterOn = false;
            intakeSS.reversing = false;
            schedule(initSequence(intakeSS, shooterSS));
            setCycle(Cycle.IDLE);
            lastAppliedIntake = IntakeSubsystem.INTAKE.OFF;   // init sequence already set these
            lastAppliedFeeder = IntakeSubsystem.FEEDER.OFF;
            lastAppliedShooterOn = false;
        }

        // ---------------- Cycle start / stop (RB) ----------------
        if (currentGamepad1.right_bumper && !previousGamepad1.right_bumper) {
            logEvent("BTN RB (cycle " + cycle + ")");
            if (cycle == Cycle.INTAKING || cycle == Cycle.LOADING || cycle == Cycle.PURGE) {
                toIdle();
            } else if (cycle != Cycle.SHOOTING) {
                startCycle();
            }
        }

        // ---------------- Shoot (LB, only with the shooter running) ----------------
        if (currentGamepad1.left_bumper && !previousGamepad1.left_bumper) {
            if (cycle == Cycle.SHOOTING) {
                logEvent("BTN LB stop shot");
                toIdle();
            } else if (!shooterOn) {
                logEvent("BTN LB ignored (shooter OFF)");
                lbNote = "LB ignored - shooter is OFF (press B)";
            } else {
                logEvent(String.format(Locale.US, "BTN LB SHOT START v1=%.0f/%.0f v2=%.0f/%.0f ready=%b",
                        shooterSS.v1, shooterSS.target1, shooterSS.v2, shooterSS.target2, shooterSS.isReadyToShoot()));
                schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.OPEN));
                setCycle(Cycle.SHOOTING);
            }
        }

        // ---------------- Reverse / eject (X hold): flap OPEN while held ----------------
        intakeSS.reversing = currentGamepad1.x;
        if (currentGamepad1.x && !previousGamepad1.x) {
            logEvent("BTN X eject start");
            schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.OPEN));
        }
        if (!currentGamepad1.x && previousGamepad1.x) {
            logEvent("BTN X eject end");
            // X released: flap back to what the cycle needs (open only while shooting / purging)
            boolean open = cycle == Cycle.SHOOTING || cycle == Cycle.PURGE;
            schedule(shooterSS.FLAPCommand(open ? ShooterSubsystem.FLAP.OPEN : ShooterSubsystem.FLAP.CLOSE));
        }

        // ---------------- Manual shooter on/off (B) ----------------
        if (currentGamepad1.b && !previousGamepad1.b) {
            logEvent("BTN B shooter " + (shooterOn ? "OFF" : "ON"));
            shooterOn = !shooterOn;
            if (!shooterOn && cycle == Cycle.SHOOTING) toIdle();
        }

        // ---------------- Stop / purge ----------------
        if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
            logEvent("BTN DPAD_LEFT stop");
            toIdle();
        }
        if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right
                && (cycle == Cycle.IDLE || cycle == Cycle.FULL)) {
            logEvent("BTN DPAD_RIGHT purge");
            schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.OPEN));
            setCycle(Cycle.PURGE);
        }

        // ---------------- Servo2 ----------------
        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            schedule(shooterSS.SERVO2Command(ShooterSubsystem.SERVO2.CLOSE));
        }
        if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
            schedule(shooterSS.SERVO2Command(ShooterSubsystem.SERVO2.OPEN));
        }

        // ---------------- Peak current reset (gamepad 2 A) ----------------
        if (currentMonitor && currentGamepad2.a && !previousGamepad2.a) {
            resetPeakCurrents();
        }

        // ---------------- Cycle (beams) ----------------
        updateBeamTimers();
        updateCycle();

        // ---------------- Apply shooter only on change ----------------
        if (shooterOn != lastAppliedShooterOn) {
            logEvent("SHOOTER " + (shooterOn ? "ON" : "OFF") + " (cycle " + cycle + ")");
            schedule(shooterSS.SHOOTERCommand(shooterOn ? ShooterSubsystem.SHOOTER.ON : ShooterSubsystem.SHOOTER.OFF));
            lastAppliedShooterOn = shooterOn;
        }

        // ---------------- Apply intake / feeder only on change ----------------
        applyIntakeFeeder();

        readMotorCurrents();

        telemetry.addData("Loop ms", loopMs);
        telemetry.addData("Loop max", maxLoopMs);
        telemetry.addData("Hz", loopMs > 0 ? 1000.0 / loopMs : 0);
        telemetry.addLine("------------------------------");
        telemetry.addData("Cycle", "%s%s  (#%d, %.1f s)", cycle, intakeSS.reversing ? " - REVERSE (X)" : "",
                cycleCount, stateTimer.seconds());
        telemetry.addData("Next", nextStepText());
        if (!lbNote.isEmpty()) telemetry.addLine(lbNote);
        telemetry.addData("Shooter On", shooterOn);
        telemetry.addData("Shooter Ready", shooterSS.isReadyToShoot());
        // ---- tuning: Dashboard "Globals" SHOOTER8_1_* / SHOOTER8_2_* (applied on the next loop) ----
        updateShotDip();
        addShooterTelemetry("Shooter1", shooterSS.target1, shooterSS.v1, shooterSS.power1, shooterSS.ff1,
                shooterSS.kvEstimate1(), shooterSS.shot1,
                SHOOTER8_1_kS, SHOOTER8_1_kV, SHOOTER8_1_kP, SHOOTER8_1_kD);
        addShooterTelemetry("Shooter2", shooterSS.target2, shooterSS.v2, shooterSS.power2, shooterSS.ff2,
                shooterSS.kvEstimate2(), shooterSS.shot2,
                SHOOTER8_2_kS, SHOOTER8_2_kV, SHOOTER8_2_kP, SHOOTER8_2_kD);
        telemetry.addData("Battery", "%.2f V  (scale %.3f)", shooterSS.voltage, shooterSS.voltageScale);
        telemetry.addData("Shot dip 1 / 2 (lowest in last shot)", "%s / %s", dipText(dip1), dipText(dip2));
        telemetry.addLine();
        telemetry.addData("B1 / B2 / B3 / B4", "%s / %s / %s / %s", beamText(b1), beamText(b2), beamText(b3), beamText(b4));
        telemetry.addData("Intake / Feeder", "%s %.2f / %s %.2f",
                intakeSS.intake, intakeSS.intakePower, intakeSS.feeder, intakeSS.feederPower);
        telemetry.addData("Flap / Servo2", "%s / %s", shooterSS.flap, shooterSS.servo2);
        telemetry.addData("Drive", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("Heading", "%.1f", Math.toDegrees(Angle.normalizeSigned(follower.pose().heading())));
        if (currentMonitor) {
            telemetry.addLine("------ Current (A) live / peak   (GP2 A = reset) ------");
            for (int i = 0; i < MOTOR_NAMES.length; i++) {
                telemetry.addData(MOTOR_NAMES[i], "%5.2f / %5.2f", motorAmps[i], motorPeakAmps[i]);
            }
            telemetry.addData("TOTAL", "%5.2f / %5.2f", totalAmps, totalPeakAmps);
        }
        if (log != null) {
            telemetry.addData("Run log", log.isOpen() ? log.fileName + "  (" + log.lines + " lines)"
                    : "FAILED: " + log.error);
        }
        telemetry.update();

        sendDashboardGraphs();
        logLoop();
    }

    // =====================================================================================
    //                                      RUN LOG
    // =====================================================================================

    private void startLog() {
        log = new RunLogger("teleop8");
        if (!log.isOpen()) return;
        log.comment("Simple TeleOp 8 (Cycles, kS kV kP kD) run log - " + log.fileName);
        log.comment("S = sample every loop, E = event. ms = time since START. velocities ticks/s, powers 0..1");
        log.comment("cycle: IDLE INTAKING LOADING FULL SHOOTING PURGE | rev = X eject held | beams 1 = broken");
        log.comment("cycle settings: ALL_BROKEN_S=" + Globals.ALL_BROKEN_S + " FEED_DELAY_S=" + Globals.FEED_DELAY_S
                + " CLEAR_S=" + Globals.CLEAR_S + " SHOT_MAX_S=" + Globals.SHOT_MAX_S
                + " SLOW_INTAKE_POWER=" + Globals.SLOW_INTAKE_POWER + " SLOW_FEEDER_POWER=" + Globals.SLOW_FEEDER_POWER);
        lastParams = paramsText();
        log.comment("params: " + lastParams);
        log.header("ms,loop_ms,cycle,rev,b1,b2,b3,b4,intake,intake_pwr,feeder,feeder_pwr,flap,shooter_on,"
                + "t1,v1,p1,boost1,t2,v2,p2,boost2,batt_v,v_scale");
        log.event("START field_centric=" + fieldCentric);
    }

    /** All the shooter tuning numbers in one line (logged at start and whenever one changes). */
    private String paramsText() {
        return String.format(Locale.US,
                "S1 vel=%.0f kS=%.4f kV=%.7f kP=%.5f kD=%.7f boost=%b enter=%.0f exit=%.0f pwr=%.2f | "
                        + "S2 vel=%.0f kS=%.4f kV=%.7f kP=%.5f kD=%.7f boost=%b enter=%.0f exit=%.0f pwr=%.2f | "
                        + "dFilter=%.2f vComp=%b nomV=%.2f vFilter=%.2f readyTol=%.0f dropDetect=%.0f",
                Globals.SHOOTER8_1_VELOCITY, Globals.SHOOTER8_1_kS, Globals.SHOOTER8_1_kV, Globals.SHOOTER8_1_kP, Globals.SHOOTER8_1_kD,
                Globals.SHOOTER8_1_BOOST_ENABLED, Globals.SHOOTER8_1_BOOST_ENTER, Globals.SHOOTER8_1_BOOST_EXIT, Globals.SHOOTER8_1_BOOST_POWER,
                Globals.SHOOTER8_2_VELOCITY, Globals.SHOOTER8_2_kS, Globals.SHOOTER8_2_kV, Globals.SHOOTER8_2_kP, Globals.SHOOTER8_2_kD,
                Globals.SHOOTER8_2_BOOST_ENABLED, Globals.SHOOTER8_2_BOOST_ENTER, Globals.SHOOTER8_2_BOOST_EXIT, Globals.SHOOTER8_2_BOOST_POWER,
                Globals.SHOOTER8_D_FILTER, Globals.SHOOTER8_VOLTAGE_COMP, Globals.SHOOTER8_NOMINAL_VOLTAGE,
                Globals.SHOOTER8_VOLTAGE_FILTER, Globals.SHOOTER8_READY_TOL, Globals.SHOOTER8_DROP_DETECT);
    }

    private void logEvent(String text) {
        if (log != null) log.event(text);
    }

    /** Every loop: one sample line + events for boost on/off, detected shots and Dashboard parameter changes. */
    private void logLoop() {
        if (log == null || !log.isOpen()) return;

        log.sample(String.format(Locale.US,
                "%.1f,%s,%d,%d,%d,%d,%d,%s,%.2f,%s,%.2f,%s,%d,%.0f,%.0f,%.3f,%d,%.0f,%.0f,%.3f,%d,%.2f,%.3f",
                loopMs, cycle, intakeSS.reversing ? 1 : 0, b1 ? 1 : 0, b2 ? 1 : 0, b3 ? 1 : 0, b4 ? 1 : 0,
                intakeSS.intake, intakeSS.intakePower, intakeSS.feeder, intakeSS.feederPower,
                shooterSS.flap, shooterOn ? 1 : 0,
                shooterSS.target1, shooterSS.v1, shooterSS.power1, shooterSS.ff1.boosting ? 1 : 0,
                shooterSS.target2, shooterSS.v2, shooterSS.power2, shooterSS.ff2.boosting ? 1 : 0,
                shooterSS.voltage, shooterSS.voltageScale));

        if (shooterSS.ff1.boosting != lastBoost1) {
            log.event("BOOST1 " + (shooterSS.ff1.boosting ? "ON" : "OFF") + String.format(Locale.US, " v1=%.0f", shooterSS.v1));
            lastBoost1 = shooterSS.ff1.boosting;
        }
        if (shooterSS.ff2.boosting != lastBoost2) {
            log.event("BOOST2 " + (shooterSS.ff2.boosting ? "ON" : "OFF") + String.format(Locale.US, " v2=%.0f", shooterSS.v2));
            lastBoost2 = shooterSS.ff2.boosting;
        }
        if (shooterSS.shot1.shots != lastShots1) {
            log.event(String.format(Locale.US, "SHOT1 #%d drop=%.0f recovery_ms=%.0f",
                    shooterSS.shot1.shots, shooterSS.shot1.lastDrop, shooterSS.shot1.lastRecoveryMs));
            lastShots1 = shooterSS.shot1.shots;
        }
        if (shooterSS.shot2.shots != lastShots2) {
            log.event(String.format(Locale.US, "SHOT2 #%d drop=%.0f recovery_ms=%.0f",
                    shooterSS.shot2.shots, shooterSS.shot2.lastDrop, shooterSS.shot2.lastRecoveryMs));
            lastShots2 = shooterSS.shot2.shots;
        }
        if (++paramCheckLoops >= 25) {   // ~0.5 s: did a Dashboard value change?
            paramCheckLoops = 0;
            String p = paramsText();
            if (!p.equals(lastParams)) {
                log.event("PARAMS " + p);
                lastParams = p;
            }
        }
    }

    /** One shooter's tuning block on the Driver Station. */
    private void addShooterTelemetry(String name, double target, double actual, double power,
                                     VelocityFFController ff, double kvEstimate, ShooterSubsystem8.ShotTracker shot,
                                     double kS, double kV, double kP, double kD) {
        telemetry.addData(name + (ff.boosting ? " BOOST" : ""), "target %.0f | actual %.0f | error %.0f | power %.3f",
                target, actual, target - actual, power);
        telemetry.addData("  kS / kV / kP / kD", "%.3f / %.6f / %.4f / %.6f", kS, kV, kP, kD);
        telemetry.addData("  terms kS / kV / kP / kD", "%.3f / %.3f / %.3f / %.3f", ff.ksTerm, ff.ffTerm, ff.pTerm, ff.dTerm);
        telemetry.addData("  kV estimate", Double.isNaN(kvEstimate) ? "- (not at speed / boosting)" : String.format("%.6f", kvEstimate));
        telemetry.addData("  last drop / recovery / shots", "%.0f t/s / %.0f ms / %d", shot.lastDrop, shot.lastRecoveryMs, shot.shots);
    }

    /** Lowest flywheel speed of each motor during the current / last SHOOTING step (smaller dip = better tune). */
    private void updateShotDip() {
        boolean shooting = cycle == Cycle.SHOOTING;
        if (shooting && !wasShooting) {
            dip1 = Double.MAX_VALUE;
            dip2 = Double.MAX_VALUE;
        }
        if (shooting) {
            dip1 = Math.min(dip1, shooterSS.v1);
            dip2 = Math.min(dip2, shooterSS.v2);
        }
        wasShooting = shooting;
    }

    private static String dipText(double dip) {
        return dip == Double.MAX_VALUE ? "-" : String.format("%.0f", dip);
    }

    /** Numbers for FTC Dashboard graphs (true / false sent as 1 / 0). */
    private void sendDashboardGraphs() {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("cycle state", cycle.ordinal());   // 0 IDLE 1 INTAKING 2 LOADING 3 FULL 4 SHOOTING 5 PURGE
        packet.put("shooter1 target vel", shooterSS.target1);
        packet.put("shooter1 actual vel", shooterSS.v1);
        packet.put("shooter1 power x1000", shooterSS.power1 * 1000);   // same scale as velocity on the graph
        packet.put("shooter1 boosting", shooterSS.ff1.boosting ? 1 : 0);
        packet.put("shooter2 target vel", shooterSS.target2);
        packet.put("shooter2 actual vel", shooterSS.v2);
        packet.put("shooter2 power x1000", shooterSS.power2 * 1000);
        packet.put("shooter2 boosting", shooterSS.ff2.boosting ? 1 : 0);
        packet.put("battery voltage", shooterSS.voltage);
        packet.put("b1", b1 ? 1 : 0);
        packet.put("b2", b2 ? 1 : 0);
        packet.put("b3", b3 ? 1 : 0);
        packet.put("b4", b4 ? 1 : 0);
        packet.put("flap open", shooterSS.flap == ShooterSubsystem.FLAP.OPEN ? 1 : 0);
        packet.put("intake power", intakeSS.intakePower);
        packet.put("feeder power", intakeSS.feederPower);
        if (currentMonitor) {
            for (int i = 0; i < MOTOR_NAMES.length; i++) packet.put("current " + MOTOR_NAMES[i], motorAmps[i]);
            packet.put("current total", totalAmps);
        }
        packet.put("loop ms", loopMs);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    @Override
    public void reset() {
        // OpMode stopped: everything off
        if (log != null) {
            logEvent(String.format(Locale.US, "STOP shots1=%d shots2=%d max_loop_ms=%.1f",
                    shooterSS.shot1.shots, shooterSS.shot2.shots, maxLoopMs));
            log.close();
        }
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        super.reset();
    }

    // =====================================================================================
    //                                       CYCLE
    // =====================================================================================

    private void startCycle() {
        schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.CLOSE));
        cycleCount++;
        setCycle(Cycle.INTAKING);
    }

    private void toIdle() {
        schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.CLOSE));
        setCycle(Cycle.IDLE);
    }

    private void setCycle(Cycle next) {
        if (next != cycle) {
            logEvent(String.format(Locale.US, "CYCLE %s -> %s  beams=%d%d%d%d v1=%.0f v2=%.0f",
                    cycle, next, b1 ? 1 : 0, b2 ? 1 : 0, b3 ? 1 : 0, b4 ? 1 : 0, shooterSS.v1, shooterSS.v2));
        }
        cycle = next;
        stateTimer.reset();
        lbNote = "";
    }

    private void updateBeamTimers() {
        boolean broken = b1 && b2 && b3 && b4;   // FULL needs all 4 beams (b4 added 2026-11-29)
        boolean clear = !b1 && !b2 && !b3 && !b4;  // shot ends when all 4 beams are clear
        if (broken && !allBrokenLast) allBrokenTimer.reset();
        if (clear && !allClearLast) allClearTimer.reset();
        allBrokenLast = broken;
        allClearLast = clear;
    }

    private void updateCycle() {
        if (intakeSS.reversing) return;   // X held: the cycle waits

        switch (cycle) {
            case INTAKING:
                if (b2) {
                    shooterOn = true;            // first cycle: shooter starts here, then stays on
                                                 // (intake + feeder keep running until all 4 beams)
                    setCycle(Cycle.LOADING);
                }
                break;

            case LOADING:
                if (allBrokenLast && allBrokenTimer.seconds() >= ALL_BROKEN_S) {
                    setCycle(Cycle.FULL);
                }
                break;

            case SHOOTING: {
                boolean feeding = stateTimer.seconds() >= FEED_DELAY_S;
                boolean empty = feeding && allClearLast && allClearTimer.seconds() >= CLEAR_S;
                boolean timeout = stateTimer.seconds() >= SHOT_MAX_S;
                if (empty || timeout) {
                    if (AUTO_NEXT_CYCLE) {
                        startCycle();
                    } else {
                        toIdle();
                    }
                }
                break;
            }

            default:
                break;
        }
    }

    /** Works out what intake + feeder should do now and schedules the commands only when it changes. */
    private void applyIntakeFeeder() {
        IntakeSubsystem.INTAKE wantIntake;
        IntakeSubsystem.FEEDER wantFeeder;

        switch (cycle) {
            case INTAKING:
                wantIntake = IntakeSubsystem.INTAKE.ON;
                wantFeeder = IntakeSubsystem.FEEDER.ON;
                break;
            case LOADING:   // feeder stops while b2 + b3 are broken, intake keeps running until all 4 (FULL)
                wantIntake = IntakeSubsystem.INTAKE.ON;
                wantFeeder = (b2 && b3) ? IntakeSubsystem.FEEDER.OFF : IntakeSubsystem.FEEDER.ON;
                break;
            case SHOOTING:
                boolean feeding = stateTimer.seconds() >= FEED_DELAY_S;
                wantIntake = feeding ? IntakeSubsystem.INTAKE.SLOW : IntakeSubsystem.INTAKE.OFF;
                wantFeeder = feeding ? IntakeSubsystem.FEEDER.SLOW : IntakeSubsystem.FEEDER.OFF;
                break;
            case PURGE:
                wantIntake = IntakeSubsystem.INTAKE.PURGE;
                wantFeeder = IntakeSubsystem.FEEDER.PURGE;
                break;
            default:   // IDLE, FULL
                wantIntake = IntakeSubsystem.INTAKE.OFF;
                wantFeeder = IntakeSubsystem.FEEDER.OFF;
                break;
        }
        // (X held: IntakeSubsystem.periodic() reverses both motors over these states)

        if (wantIntake != lastAppliedIntake || wantFeeder != lastAppliedFeeder) {
            schedule(new ParallelCommandGroup(
                    intakeSS.INTAKECommand(wantIntake),
                    intakeSS.FEEDERCommand(wantFeeder)
            ));
            lastAppliedIntake = wantIntake;
            lastAppliedFeeder = wantFeeder;
        }
    }

    private String nextStepText() {
        switch (cycle) {
            case IDLE:     return "RB = start intaking";
            case INTAKING: return "waiting for b2";
            case LOADING:  return "waiting for b1 + b2 + b3 + b4";
            case FULL:     return shooterOn ? "LB = shoot" : "press B (shooter), then LB";
            case SHOOTING: return stateTimer.seconds() < FEED_DELAY_S ? "flap opening" : "feeding - waiting for all beams clear";
            case PURGE:    return "dpad left = stop";
            default:       return "";
        }
    }

    // =====================================================================================
    //                                      HELPERS
    // =====================================================================================

    public void resetYaw() {
        Pose p = follower.pose();
        follower.setPose(new Pose(p.x(), p.y(), 0));
    }

    private static double deadzone(double value) {
        return Math.abs(value) < 0.05 ? 0 : value;
    }

    private static String beamText(boolean broken) {
        return broken ? "BROKEN" : "clear";
    }

    private void readMotorCurrents() {
        if (!currentMonitor) return;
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
}
