package org.firstinspires.ftc.teamcode.simple;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FEEDER_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FULL_SPEED_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.RAMP_FULL_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_FEEDER_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.StrafeSpeed;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.TELE_TURRET_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.turnSpeed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.SensorThread;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flap;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flywheel;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Mode;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Servo2;

/*
 * ============================== SIMPLE TELEOP 5 (CYCLES) ==============================
 *
 * POLLEN only. The limit switches are not read. Intake / feeder / flap run as a CYCLE,
 * driven by the 3 beams (b1, b2, b3). This file owns the intake + feeder powers itself
 * (IntakeSubsystem's shot steps and the RAMP FULL rule are NOT used here).
 *
 * THE CYCLE
 *
 *   INTAKING   RB (or auto after a shot): flap CLOSED, intake ON, feeder ON
 *      |  b2 broken
 *      v
 *   LOADING    intake + feeder keep running, flap stays CLOSED.
 *      |       Shooter turns ON here if it is off (= the first cycle). After that it stays on.
 *      |  b1 + b2 + b3 all broken for RAMP_FULL_S
 *      v
 *   FULL       intake + feeder OFF. Waiting for LB.
 *      |  LB  (only if the shooter is running)
 *      v
 *   SHOOTING   flap OPEN, after FEED_DELAY_S intake + feeder ON at the shot powers -> pollen goes
 *      |       into the shooter.
 *      |  all 3 beams clear for CLEAR_S   (or SHOT_MAX_S safety timeout)
 *      v
 *   INTAKING   next cycle starts by itself (AUTO_NEXT_CYCLE) - or IDLE + RB if you turn that off.
 *
 *   LB works from INTAKING / LOADING / FULL too (shoot whatever is inside), never while the
 *   shooter is off. LB during SHOOTING = stop the shot (flap closed, IDLE).
 *
 * ---------------------------------- GAMEPAD 1 ----------------------------------
 *   Left stick          drive              Right stick x     turn
 *   Right stick click   reset heading (field centric "forward")
 *   RB                  start a cycle (intake + feeder ON, flap CLOSED) / stop it (IDLE)
 *   LB                  shoot (shooter must be ON) / stop the shot
 *   X (hold)            reverse intake + feeder (beats everything, the cycle waits)
 *   B                   shooter ON / OFF   (OFF during a shot also ends the shot)
 *   BACK                EVERYTHING OFF (same as START)
 *   Dpad left           stop intake + feeder (IDLE, flap CLOSED)
 *   Dpad right          full speed feed with flap OPEN (purge), dpad left stops it
 *   Dpad up / down      servo2 close / open
 *   A, Y                free
 *
 * ---------------------------------- INIT (gamepad 1) ----------------------------------
 *   X   field centric <-> robot centric   (default FIELD centric, INIT only)
 *   Y   current monitor ON / OFF           (default OFF, INIT only)
 *
 * ---------------------------------- GAMEPAD 2 ----------------------------------
 *   A   reset the peak currents (current monitor ON only)
 *
 * Numbers: SimpleSettings (powers, RAMP_FULL_S, flapOpen / flapClose) + "SimpleTeleOp5" on the
 * Dashboard for the cycle timings below.
 */
@Config
@TeleOp(name = "Simple TeleOp 5 (Cycles)", group = "Simple")
public class SimpleTeleOp5 extends OpMode {

    // ------------------------------ cycle timings (Dashboard "SimpleTeleOp5") ------------------------------
    public static double FEED_DELAY_S = 0.15;      // SHOOTING: flap opens, feeding starts this much later
    public static double CLEAR_S = 0.3;            // SHOOTING ends when all 3 beams are clear this long
    public static double SHOT_MAX_S = 3.0;         // SHOOTING ends anyway after this long (stuck pollen)
    public static boolean AUTO_NEXT_CYCLE = true;  // after a shot start INTAKING by itself (false = IDLE, press RB)

    public enum Cycle { IDLE, INTAKING, LOADING, FULL, SHOOTING, FULL_SPEED }

    // ------------------------------ hardware + subsystems ------------------------------
    private final SimpleHardware robot = new SimpleHardware();
    private Follower follower;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;      // only needed by the SensorThread - its periodic() is NOT called
    private SensorThread sensors;

    // ------------------------------ cycle state ------------------------------
    private Cycle cycle = Cycle.IDLE;
    private boolean reversing = false;
    private int cycleCount = 0;
    private final ElapsedTime stateTimer = new ElapsedTime();     // time in the current state
    private final ElapsedTime allBrokenTimer = new ElapsedTime(); // time b1 + b2 + b3 have all been broken
    private final ElapsedTime allClearTimer = new ElapsedTime();  // time b1 + b2 + b3 have all been clear
    private boolean allBrokenLast = false, allClearLast = false;
    private String lbNote = "";
    private double intakePower = 0, feederPower = 0;

    // ------------------------------ drive ------------------------------
    private boolean fieldCentric = true;     // INIT: gamepad 1 X
    private double headingOffset = 0;

    // ------------------------------ turret (held still) ------------------------------
    private double turretSentPos = Double.NaN;

    // ------------------------------ timing ------------------------------
    private final ElapsedTime loopTimer = new ElapsedTime();

    // ------------------------------ current monitor (INIT: gamepad 1 Y) ------------------------------
    private static final double CURRENT_READ_MS = 100;
    private static final String[] MOTOR_NAMES = {"fl", "fr", "bl", "br", "intake", "feeder", "shooter1", "shooter2"};
    private final DcMotorEx[] currentMotors = new DcMotorEx[MOTOR_NAMES.length];
    private final double[] motorAmps = new double[MOTOR_NAMES.length];
    private final double[] motorPeakAmps = new double[MOTOR_NAMES.length];
    private double totalAmps = 0, totalPeakAmps = 0;
    private final ElapsedTime currentTimer = new ElapsedTime();
    private boolean currentMonitor = false;

    // =====================================================================================
    //                                       INIT
    // =====================================================================================

    @Override
    public void init() {
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        shooter = new ShooterSubsystem(robot);
        intake = new IntakeSubsystem(robot, shooter);
        sensors = new SensorThread(robot, intake, shooter);
        sensors.useRampFull = false;        // this file does the "all 3 broken" rule itself
        sensors.countPollen = false;
        sensors.useLimitSwitches = false;   // POLLEN only - limit switches not read

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            currentMotors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) fieldCentric = !fieldCentric;
        if (gamepad1.yWasPressed()) currentMonitor = !currentMonitor;

        telemetry.addLine("Simple TeleOp 5 (Cycles) ready - POLLEN only");
        telemetry.addData("DRIVE (GP1 X)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("CURRENT MONITOR (GP1 Y)", currentMonitor ? "ON" : "OFF");
        telemetry.addLine("Drive mode + current monitor can only be changed now, in INIT");
        if (fieldCentric) {
            telemetry.addLine("Field centric: point the robot 'forward' (away from drivers) before START");
        }
        telemetry.update();
    }

    // =====================================================================================
    //                                       START
    // =====================================================================================

    @Override
    public void start() {
        allOff();
        shooter.setServo2(Servo2.CLOSE);
        shooter.forceMode(Mode.POLLEN);
        sensors.start();
        loopTimer.reset();
        currentTimer.reset();
    }

    // =====================================================================================
    //                                       LOOP
    // =====================================================================================

    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        checkButtons();
        updateBeamTimers();
        updateCycle();
        setMotorPowers();
        shooter.periodic();      // flywheel PIDF
        holdTurret();
        drive();

        showTelemetry(loopMs);
    }

    @Override
    public void stop() {
        if (sensors != null) sensors.stop();
        setPowers(0, 0);
        if (shooter != null) shooter.stop();
        if (follower != null) follower.stop();
    }

    // =====================================================================================
    //                                      BUTTONS
    // =====================================================================================

    private void checkButtons() {
        // drive
        if (gamepad1.rightStickButtonWasPressed()) {
            headingOffset = follower.pose().heading();
        }

        // RB: start a cycle / stop it
        if (gamepad1.rightBumperWasPressed()) {
            if (cycle == Cycle.INTAKING || cycle == Cycle.LOADING || cycle == Cycle.FULL_SPEED) {
                toIdle();
            } else if (cycle != Cycle.SHOOTING) {
                startCycle();          // IDLE or FULL
            }
        }

        // LB: shoot / stop the shot
        if (gamepad1.leftBumperWasPressed()) {
            if (cycle == Cycle.SHOOTING) {
                toIdle();
            } else if (!shooter.isOn()) {
                lbNote = "LB ignored - shooter is OFF (press B)";
            } else {
                startShot();
            }
        }

        // X: reverse while held
        if (gamepad1.xWasPressed()) reversing = true;
        if (gamepad1.xWasReleased()) reversing = false;

        // B: shooter on / off
        if (gamepad1.bWasPressed()) {
            if (shooter.isOn()) {
                shooter.setFlywheel(Flywheel.OFF);
                if (cycle == Cycle.SHOOTING) toIdle();   // can't shoot without the flywheel
            } else {
                shooter.setFlywheel(Flywheel.ON);
            }
        }

        // BACK: everything off
        if (gamepad1.backWasPressed()) {
            allOff();
        }

        // dpad left: stop, dpad right: full speed purge
        if (gamepad1.dpadLeftWasPressed()) {
            toIdle();
        }
        if (gamepad1.dpadRightWasPressed() && (cycle == Cycle.IDLE || cycle == Cycle.FULL)) {
            shooter.setFlap(Flap.OPEN);
            setState(Cycle.FULL_SPEED);
        }

        // servo2
        if (gamepad1.dpadUpWasPressed()) shooter.setServo2(Servo2.CLOSE);
        if (gamepad1.dpadDownWasPressed()) shooter.setServo2(Servo2.OPEN);

        // current monitor
        if (currentMonitor && gamepad2.aWasPressed()) resetPeakCurrents();
    }

    // =====================================================================================
    //                                       CYCLE
    // =====================================================================================

    private void startCycle() {
        shooter.setFlap(Flap.CLOSE);
        cycleCount++;
        setState(Cycle.INTAKING);
    }

    private void startShot() {
        shooter.setFlap(Flap.OPEN);
        setState(Cycle.SHOOTING);
    }

    private void toIdle() {
        shooter.setFlap(Flap.CLOSE);
        setState(Cycle.IDLE);
    }

    private void allOff() {
        reversing = false;
        shooter.setFlywheel(Flywheel.OFF);
        toIdle();
    }

    private void setState(Cycle next) {
        cycle = next;
        stateTimer.reset();
        lbNote = "";
    }

    private boolean allBroken() {
        return sensors.b1Broken && sensors.b2Broken && sensors.b3Broken;
    }

    private boolean allClear() {
        return !sensors.b1Broken && !sensors.b2Broken && !sensors.b3Broken;
    }

    // how long "all broken" / "all clear" has been true
    private void updateBeamTimers() {
        boolean broken = allBroken();
        boolean clear = allClear();
        if (broken && !allBrokenLast) allBrokenTimer.reset();
        if (clear && !allClearLast) allClearTimer.reset();
        allBrokenLast = broken;
        allClearLast = clear;
    }

    private void updateCycle() {
        if (reversing) return;   // X held: the cycle waits, nothing moves on

        switch (cycle) {
            case INTAKING:
                if (sensors.b2Broken) {
                    // b2: shooter ON for the first cycle, intake + feeder keep running, flap stays closed
                    if (!shooter.isOn()) shooter.setFlywheel(Flywheel.ON);
                    setState(Cycle.LOADING);
                }
                break;

            case LOADING:
                if (allBrokenLast && allBrokenTimer.seconds() >= RAMP_FULL_S) {
                    setState(Cycle.FULL);   // all 3 broken: intake + feeder off
                }
                break;

            case SHOOTING: {
                boolean feeding = stateTimer.seconds() >= FEED_DELAY_S;
                boolean empty = feeding && allClearLast && allClearTimer.seconds() >= CLEAR_S;
                boolean timeout = stateTimer.seconds() >= SHOT_MAX_S;
                if (empty || timeout) {
                    if (AUTO_NEXT_CYCLE) {
                        startCycle();       // flap CLOSED, intake + feeder ON
                    } else {
                        toIdle();
                    }
                }
                break;
            }

            default:   // IDLE, FULL, FULL_SPEED: wait for a button
                break;
        }
    }

    private void setMotorPowers() {
        if (reversing) {
            setPowers(REVERSE_POWER, -REVERSE_POWER);
            return;
        }
        switch (cycle) {
            case INTAKING:
                setPowers(-INTAKE_POWER, FEEDER_POWER);
                break;
            case LOADING:   // feeder keeps running - it only stops when all 3 beams are broken (FULL)
                setPowers(-INTAKE_POWER, FEEDER_POWER);
                break;
            case SHOOTING:
                if (stateTimer.seconds() >= FEED_DELAY_S) {
                    setPowers(-SHOOT_INTAKE_POWER, SHOOT_FEEDER_POWER);
                } else {
                    setPowers(0, 0);   // flap still opening
                }
                break;
            case FULL_SPEED:
                setPowers(-FULL_SPEED_POWER, FULL_SPEED_POWER);
                break;
            default:   // IDLE, FULL
                setPowers(0, 0);
                break;
        }
    }

    // the intake pulls IN with NEGATIVE power, the feeder with POSITIVE (same as IntakeSubsystem)
    private void setPowers(double intakeMotor, double feederMotor) {
        intakePower = intakeMotor;
        feederPower = feederMotor;
        robot.intake.setPower(intakeMotor);
        robot.feeder.setPower(feederMotor);
    }

    // =====================================================================================
    //                                   DRIVE + TURRET
    // =====================================================================================

    private void drive() {
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(gamepad1.left_stick_x) * StrafeSpeed;
        double turn = deadzone(gamepad1.right_stick_x) * turnSpeed;

        double heading = 0;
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

    private void holdTurret() {
        if (TELE_TURRET_POS == turretSentPos) return;
        robot.setTurret(TELE_TURRET_POS);
        turretSentPos = TELE_TURRET_POS;
    }

    // =====================================================================================
    //                                     TELEMETRY
    // =====================================================================================

    private void showTelemetry(double loopMs) {
        readMotorCurrents();

        telemetry.addData("Loop time (ms)", "%.1f", loopMs);

        telemetry.addData("CYCLE", "%s%s   (#%d, %.1f s)", cycle, reversing ? " - REVERSE (X)" : "",
                cycleCount, stateTimer.seconds());
        telemetry.addData("next", nextStepText());
        if (!lbNote.isEmpty()) telemetry.addLine(lbNote);

        String speedNote = "";
        if (shooter.isOn()) speedNote = shooter.atSpeed() ? " - AT SPEED" : " - spinning up";
        telemetry.addData("SHOOTER (B)", shooter.flywheel + speedNote);
        telemetry.addData("target / velocity", "%.0f / %.0f", shooter.target, shooter.velocity);

        telemetry.addData("B1 / B2 / B3", "%s / %s / %s",
                beamText(sensors.b1Broken), beamText(sensors.b2Broken), beamText(sensors.b3Broken));
        telemetry.addData("intake / feeder", "%.2f / %.2f", intakePower, feederPower);
        telemetry.addData("FLAP / SERVO2", "%s / %s", shooter.flap, shooter.servo2);

        if (currentMonitor) {
            telemetry.addLine("---- CURRENT (A): live / peak   (GP2 A = reset peaks) ----");
            for (int i = 0; i < MOTOR_NAMES.length; i++) {
                telemetry.addData(MOTOR_NAMES[i], "%5.2f / %5.2f", motorAmps[i], motorPeakAmps[i]);
            }
            telemetry.addData("TOTAL", "%5.2f / %5.2f", totalAmps, totalPeakAmps);
        }

        telemetry.addData("DRIVE (set in INIT)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("Heading", "%.1f",
                Math.toDegrees(Angle.normalizeSigned(follower.pose().heading() - headingOffset)));
        telemetry.addData("Sensor thread (Hz)", "%.0f", sensors.hz);
        telemetry.update();

        sendDashboardGraphs(loopMs);
    }

    private String nextStepText() {
        switch (cycle) {
            case IDLE:       return "RB = start intaking";
            case INTAKING:   return "waiting for b2";
            case LOADING:    return "waiting for b1 + b2 + b3";
            case FULL:       return shooter.isOn() ? "LB = shoot" : "press B (shooter), then LB";
            case SHOOTING:   return stateTimer.seconds() < FEED_DELAY_S ? "flap opening" : "feeding - waiting for all beams clear";
            case FULL_SPEED: return "dpad left = stop";
            default:         return "";
        }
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

    private void sendDashboardGraphs(double loopMs) {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("cycle state", cycle.ordinal());   // 0 IDLE 1 INTAKING 2 LOADING 3 FULL 4 SHOOTING 5 FULL_SPEED
        packet.put("shooter target", shooter.target);
        packet.put("shooter velocity", shooter.velocity);
        packet.put("b1", sensors.b1Broken ? 1 : 0);
        packet.put("b2", sensors.b2Broken ? 1 : 0);
        packet.put("b3", sensors.b3Broken ? 1 : 0);
        packet.put("flap open", shooter.flap == Flap.OPEN ? 1 : 0);
        packet.put("intake power", intakePower);
        packet.put("feeder power", feederPower);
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
