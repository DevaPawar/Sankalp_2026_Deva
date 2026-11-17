package org.firstinspires.ftc.teamcode.test;

import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR2_kF;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR2_kP;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR_kD;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR_kF;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR_kI;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR_kP;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NOMINAL_VOLTAGE;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.POLLEN2_kF;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.POLLEN2_kP;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.POLLEN_kD;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.POLLEN_kF;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.POLLEN_kI;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.POLLEN_kP;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.SHOOTER_I_MAX;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.SHOOTER_READY_TOL;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.SHOOTER_VOLTAGE_COMP;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.TELE_NECTAR_VELOCITY;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.TELE_POLLEN_VELOCITY;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hdware.VelocityPIDF;

/*
 * Simple shooter test with its OWN hardware mapping (does not use FinalHardware).
 * shooter1 + shooter2 are on the same side and spin the same direction, so both motors always
 * get the same Direction (SHOOTERS_REVERSED).
 *
 * Control is the same as FinalCommandTeleOp3 / FinalShooter2Subsystem: one VelocityPIDF per motor
 * on its own encoder, voltage compensated, clipped to 0..1, sent with setPower.
 *
 * TUNING: everything is under "SimpleShooterTest" on FTC Dashboard and applies live. Values start
 * from final_Globals but are this test's own copies, so tuning here does NOT change the teleop.
 * Dashboard edits are lost when the robot app restarts - copy good values into final_Globals.
 *
 *   A      shooter on / off
 *   BACK   POLLEN <-> NECTAR
 *
 * If a velocity reads negative while spinning the right way, flip that ENCODER*_REVERSED
 * on FTC Dashboard - otherwise the PIDF sees a growing error and drives to full power.
 */
@Config
@TeleOp(name = "TEST: Simple Shooter PIDF", group = "Test")
public class SimpleShooterTest extends OpMode {

    // this test's own directions - final_Globals SHOOTER*_REVERSED are for the opposite mount
    public static boolean SHOOTERS_REVERSED = false;   // both motors, flip if the flywheel spins backwards
    public static boolean ENCODER1_REVERSED = true;
    public static boolean ENCODER2_REVERSED = true;

    // targets (ticks/s)
    public static double POLLEN_VELOCITY = TELE_POLLEN_VELOCITY;
    public static double NECTAR_VELOCITY = TELE_NECTAR_VELOCITY;

    // PIDF gains, one set per motor per mode: p, i, d, f
    public static PIDFCoefficients SHOOTER1_POLLEN = new PIDFCoefficients(POLLEN_kP, POLLEN_kI, POLLEN_kD, POLLEN_kF);
    public static PIDFCoefficients SHOOTER2_POLLEN = new PIDFCoefficients(POLLEN2_kP, POLLEN_kI, POLLEN_kD, POLLEN2_kF);
    public static PIDFCoefficients SHOOTER1_NECTAR = new PIDFCoefficients(NECTAR_kP, NECTAR_kI, NECTAR_kD, NECTAR_kF);
    public static PIDFCoefficients SHOOTER2_NECTAR = new PIDFCoefficients(NECTAR2_kP, NECTAR_kI, NECTAR_kD, NECTAR2_kF);

    public static double I_MAX = SHOOTER_I_MAX;        // integral term never adds more than this much power
    public static double READY_TOL = SHOOTER_READY_TOL; // |error| below this (ticks/s) = at speed
    public static boolean VOLTAGE_COMP = SHOOTER_VOLTAGE_COMP;

    private static final double VOLTAGE_READ_MS = 100;

    private DcMotorEx shooter1, shooter2;
    private VoltageSensor voltageSensor;

    private final VelocityPIDF pidf1 = new VelocityPIDF();
    private final VelocityPIDF pidf2 = new VelocityPIDF();
    private final ElapsedTime voltageTimer = new ElapsedTime();

    private boolean on = false;
    private boolean nectar = false;
    private boolean prevA = false;
    private boolean prevBack = false;
    private double voltage = 12;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        DcMotorSimple.Direction direction = SHOOTERS_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        for (DcMotorEx motor : new DcMotorEx[]{shooter1, shooter2}) {
            motor.setDirection(direction);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // our PIDF, not the hub's
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        voltage = voltageSensor.getVoltage();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        telemetry.addLine("A shooter on/off | BACK pollen/nectar");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.a && !prevA) {
            on = !on;
            resetPidf();
        }
        if (gamepad1.back && !prevBack) {
            nectar = !nectar;
            resetPidf();
        }
        prevA = gamepad1.a;
        prevBack = gamepad1.back;

        double v1 = ENCODER1_REVERSED ? -shooter1.getVelocity() : shooter1.getVelocity();
        double v2 = ENCODER2_REVERSED ? -shooter2.getVelocity() : shooter2.getVelocity();
        if (voltageTimer.milliseconds() >= VOLTAGE_READ_MS) {
            voltageTimer.reset();
            voltage = voltageSensor.getVoltage();
        }

        double target = 0, power1 = 0, power2 = 0;
        if (on) {
            target = nectar ? NECTAR_VELOCITY : POLLEN_VELOCITY;
            PIDFCoefficients g1 = nectar ? SHOOTER1_NECTAR : SHOOTER1_POLLEN;
            PIDFCoefficients g2 = nectar ? SHOOTER2_NECTAR : SHOOTER2_POLLEN;
            double out1 = pidf1.update(target, v1, g1.p, g1.i, g1.d, g1.f, I_MAX);
            double out2 = pidf2.update(target, v2, g2.p, g2.i, g2.d, g2.f, I_MAX);
            // battery high -> less power, battery low -> more power
            double comp = VOLTAGE_COMP && voltage > 1 ? NOMINAL_VOLTAGE / voltage : 1;
            power1 = Range.clip(out1 * comp, 0, 1);   // never drive the flywheel backwards
            power2 = Range.clip(out2 * comp, 0, 1);
        }
        shooter1.setPower(power1);
        shooter2.setPower(power2);

        double velocity = (v1 + v2) / 2;
        telemetry.addData("MODE", nectar ? "NECTAR" : "POLLEN");
        telemetry.addData("SHOOTER", on ? "ON" : "OFF");
        telemetry.addData("at speed", on && Math.abs(target - velocity) <= READY_TOL);
        telemetry.addData("target", target);
        telemetry.addData("velocity", velocity);
        telemetry.addData("shooter1 velocity", v1);
        telemetry.addData("shooter2 velocity", v2);
        telemetry.addData("shooter1 error", target - v1);
        telemetry.addData("shooter2 error", target - v2);
        telemetry.addData("shooter1 power", power1);
        telemetry.addData("shooter2 power", power2);
        telemetry.addData("shooter1 P term", pidf1.pTerm);
        telemetry.addData("shooter2 P term", pidf2.pTerm);
        telemetry.addData("shooter1 F term", pidf1.fTerm);
        telemetry.addData("shooter2 F term", pidf2.fTerm);
        telemetry.addData("battery voltage", voltage);
        telemetry.update();
    }

    @Override
    public void stop() {
        on = false;
        resetPidf();
        if (shooter1 != null) shooter1.setPower(0);
        if (shooter2 != null) shooter2.setPower(0);
    }

    private void resetPidf() {
        pidf1.reset();
        pidf2.reset();
    }
}
