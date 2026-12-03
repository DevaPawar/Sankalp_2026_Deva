package org.firstinspires.ftc.teamcode.simple1.test;

import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER7_RUNAWAY_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOOTER7_RUNAWAY_TPS;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;

/*
 * ============================== simple1: SHOOTER HUB PIDF TUNER ==============================
 *
 * Checks the shooter encoders + max speed, and can test hub PIDF numbers (its own kP..kF / TARGET
 * on the Dashboard "ShooterHubPidfTuner"). TeleOp 7 has its own per-motor numbers in Globals.
 * Change them on the Dashboard ("Globals") while it runs, then TYPE the good ones into Globals.java.
 * Motor directions come from Globals SHOOTER1_REVERSED / SHOOTER2_REVERSED (RobotHardware).
 * Shows RAW getVelocity() (no encoder flip) - that is what the hub PID sees.
 *
 * MODES (gamepad 1 dpad up / down, motors stop on every change):
 *   1 CHECK   fixed CHECK_POWER, no PID. Tells you per motor if the encoder counts the same way
 *             as the motor ("AGREES" = hub PID safe) or the opposite way ("REVERSED" = NOT safe).
 *   2 MAX     full power, no PID. Records max ticks/s per motor -> suggested kF / kP / kI.
 *   3 PIDF    hub velocity PIDF with this tuner's kP..kF (both motors), target TARGET. Graph target / v1 / v2.
 *             Safety: a motor reading backwards > SHOOTER7_RUNAWAY_TPS for SHOOTER7_RUNAWAY_S is cut.
 *
 * GAMEPAD 1
 *   A            run / stop
 *   Y            which motors: BOTH -> SHOOTER1 -> SHOOTER2
 *   Dpad up/down mode
 *   Dpad right / left   PIDF target +/- TARGET_STEP (changes TARGET)
 *   B            reset max / min readings ("shot dip" = lowest speed after reaching target)
 */
@Config
@TeleOp(name = "simple1: Shooter Hub PIDF Tuner", group = "simple1")
public class ShooterHubPidfTuner extends OpMode {

    public static double CHECK_POWER = 0.3;
    public static double TARGET_STEP = 50;
    // this tuner has its OWN numbers (both motors) - TeleOp 7 uses Globals SHOOTER7_1_* / SHOOTER7_2_*
    public static double TARGET = 1200;
    public static double kP = 1.13, kI = 0.113, kD = 0.0, kF = 11.30;

    private enum Mode { CHECK, MAX, PIDF }
    private enum Motors { BOTH, SHOOTER1, SHOOTER2 }

    private final RobotHardware robot = RobotHardware.getInstance();
    private Mode mode = Mode.CHECK;
    private Motors motors = Motors.BOTH;
    private boolean running = false;
    private boolean cut1 = false, cut2 = false;

    private double raw1, raw2, max1, max2, amps1, amps2;
    private double min1 = Double.MAX_VALUE, min2 = Double.MAX_VALUE;   // lowest speed while at target (shot dip)
    private double sentP = Double.NaN, sentI, sentD, sentF;
    private final ElapsedTime back1 = new ElapsedTime(), back2 = new ElapsedTime();
    private final ElapsedTime ampsTimer = new ElapsedTime();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap);
        applyMode();
        telemetry.addLine("Shooter Hub PIDF Tuner - start in CHECK mode");
        telemetry.update();
    }

    @Override
    public void loop() {
        robot.clearBulkCache();

        // ---------------- buttons ----------------
        if (gamepad1.aWasPressed()) {
            running = !running;
            cut1 = false;
            cut2 = false;
            back1.reset();
            back2.reset();
        }
        if (gamepad1.yWasPressed()) {
            motors = Motors.values()[(motors.ordinal() + 1) % Motors.values().length];
            running = false;
        }
        if (gamepad1.dpadUpWasPressed()) {
            mode = Mode.values()[(mode.ordinal() + Mode.values().length - 1) % Mode.values().length];
            running = false;
            applyMode();
        }
        if (gamepad1.dpadDownWasPressed()) {
            mode = Mode.values()[(mode.ordinal() + 1) % Mode.values().length];
            running = false;
            applyMode();
        }
        if (gamepad1.dpadRightWasPressed()) TARGET += TARGET_STEP;
        if (gamepad1.dpadLeftWasPressed()) TARGET = Math.max(0, TARGET - TARGET_STEP);
        if (gamepad1.bWasPressed()) resetReadings();

        // ---------------- read ----------------
        raw1 = robot.shooter1.getVelocity();
        raw2 = robot.shooter2.getVelocity();
        max1 = Math.max(max1, Math.abs(raw1));
        max2 = Math.max(max2, Math.abs(raw2));
        if (mode == Mode.PIDF && running) {
            if (raw1 > TARGET * 0.9) min1 = Math.min(min1, raw1);
            if (raw2 > TARGET * 0.9) min2 = Math.min(min2, raw2);
        }
        if (ampsTimer.milliseconds() > 100) {
            ampsTimer.reset();
            amps1 = robot.shooter1.getCurrent(CurrentUnit.AMPS);
            amps2 = robot.shooter2.getCurrent(CurrentUnit.AMPS);
        }

        boolean use1 = running && motors != Motors.SHOOTER2;
        boolean use2 = running && motors != Motors.SHOOTER1;

        // ---------------- drive the motors ----------------
        switch (mode) {
            case CHECK:
                robot.shooter1.setPower(use1 ? CHECK_POWER : 0);
                robot.shooter2.setPower(use2 ? CHECK_POWER : 0);
                break;
            case MAX:
                robot.shooter1.setPower(use1 ? 1.0 : 0);
                robot.shooter2.setPower(use2 ? 1.0 : 0);
                break;
            case PIDF:
                sendCoefficients();
                // runaway safety
                if (use1 && !cut1) {
                    if (raw1 > -SHOOTER7_RUNAWAY_TPS) back1.reset();
                    else if (back1.seconds() >= SHOOTER7_RUNAWAY_S) cut1 = true;
                }
                if (use2 && !cut2) {
                    if (raw2 > -SHOOTER7_RUNAWAY_TPS) back2.reset();
                    else if (back2.seconds() >= SHOOTER7_RUNAWAY_S) cut2 = true;
                }
                setVelocityOrStop(robot.shooter1, use1 && !cut1);
                setVelocityOrStop(robot.shooter2, use2 && !cut2);
                break;
        }

        showTelemetry();
    }

    @Override
    public void stop() {
        robot.shooter1.setPower(0);
        robot.shooter2.setPower(0);
    }

    // =====================================================================================

    private void applyMode() {
        DcMotor.RunMode rm = (mode == Mode.PIDF) ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        robot.shooter1.setPower(0);
        robot.shooter2.setPower(0);
        robot.shooter1.setMode(rm);
        robot.shooter2.setMode(rm);
        sentP = Double.NaN;
        resetReadings();
    }

    private void sendCoefficients() {
        if (kP == sentP && kI == sentI && kD == sentD && kF == sentF) return;
        robot.shooter1.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        robot.shooter2.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        sentP = kP;
        sentI = kI;
        sentD = kD;
        sentF = kF;
    }

    private static void setVelocityOrStop(DcMotorEx m, boolean on) {
        if (on) m.setVelocity(TARGET);
        else m.setPower(0);
    }

    private void resetReadings() {
        max1 = 0;
        max2 = 0;
        min1 = Double.MAX_VALUE;
        min2 = Double.MAX_VALUE;
    }

    private String checkVerdict(double raw, boolean used) {
        if (!used) return "-";
        if (raw > 50) return "AGREES -> hub PID safe";
        if (raw < -50) return "REVERSED -> hub PID NOT safe (fix wiring / keep SOFTWARE)";
        return "not moving yet...";
    }

    private void showTelemetry() {
        boolean used1 = running && motors != Motors.SHOOTER2;
        boolean used2 = running && motors != Motors.SHOOTER1;

        telemetry.addData("MODE (dpad up/down)", mode);
        telemetry.addData("MOTORS (Y)", motors);
        telemetry.addData("RUNNING (A)", running);
        telemetry.addData("Battery", "%.2f V", robot.voltageSensor.getVoltage());
        telemetry.addLine("--------------------------------");
        telemetry.addData("shooter1 raw / max (t/s)", "%.0f / %.0f   %.1f A", raw1, max1, amps1);
        telemetry.addData("shooter2 raw / max (t/s)", "%.0f / %.0f   %.1f A", raw2, max2, amps2);

        switch (mode) {
            case CHECK:
                telemetry.addData("power", CHECK_POWER);
                telemetry.addData("shooter1 encoder", checkVerdict(raw1, used1));
                telemetry.addData("shooter2 encoder", checkVerdict(raw2, used2));
                telemetry.addLine("Also check the wheel spins the SHOOTING way - if not, flip SHOOTERn_REVERSED.");
                break;
            case MAX: {
                double max = Math.max(max1, max2);
                if (max > 0) {
                    double f = 32767.0 / max;
                    telemetry.addData("suggested kF", "%.2f   (32767 / %.0f)", f, max);
                    telemetry.addData("suggested kP", "%.2f   (0.1 x kF)", f * 0.1);
                    telemetry.addData("suggested kI", "%.3f   (0.1 x kP)", f * 0.01);
                    telemetry.addLine("Run 3-5 s at full battery, then copy into Globals SHOOTER7_1_k* / SHOOTER7_2_k*");
                }
                break;
            }
            case PIDF:
                telemetry.addData("target (dpad L/R)", "%.0f", TARGET);
                telemetry.addData("kP / kI / kD / kF", "%.3f / %.3f / %.3f / %.3f", kP, kI, kD, kF);
                telemetry.addData("error 1 / 2", "%.0f / %.0f", TARGET - raw1, TARGET - raw2);
                telemetry.addData("shot dip (lowest) 1 / 2", "%s / %s", dipText(min1), dipText(min2));
                if (cut1) telemetry.addLine("!! shooter1 CUT - reading backwards (encoder reversed). Do NOT use hub PID on it.");
                if (cut2) telemetry.addLine("!! shooter2 CUT - reading backwards (encoder reversed). Do NOT use hub PID on it.");
                break;
        }
        telemetry.update();

        TelemetryPacket p = new TelemetryPacket();
        p.put("target", mode == Mode.PIDF && running ? TARGET : 0);
        p.put("v1", raw1);
        p.put("v2", raw2);
        p.put("amps1", amps1);
        p.put("amps2", amps2);
        FtcDashboard.getInstance().sendTelemetryPacket(p);
    }

    private static String dipText(double min) {
        return min == Double.MAX_VALUE ? "-" : String.format("%.0f", min);
    }
}
