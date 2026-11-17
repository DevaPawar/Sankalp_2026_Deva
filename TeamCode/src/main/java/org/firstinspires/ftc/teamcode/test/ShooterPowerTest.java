package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * Open loop shooter test, no PIDF: both motors run at POWER (FTC Dashboard, applies live).
 * Own hardware mapping. shooter1 + shooter2 are on the same side and spin the same direction,
 * so both motors always get the same Direction (SHOOTERS_REVERSED, applied at init).
 *
 *   A   shooter on / off
 */
@Config
@TeleOp(name = "TEST: Shooter Power", group = "Test")
public class ShooterPowerTest extends OpMode {

    public static double POWER = 0.5;                  // 0..1
    public static boolean SHOOTERS_REVERSED = false;   // both motors, flip if the flywheel spins backwards

    private DcMotorEx shooter1, shooter2;
    private boolean on = false;
    private boolean prevA = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        DcMotorSimple.Direction direction = SHOOTERS_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        for (DcMotorEx motor : new DcMotorEx[]{shooter1, shooter2}) {
            motor.setDirection(direction);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("A shooter on/off, POWER on FTC Dashboard");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.a && !prevA) on = !on;
        prevA = gamepad1.a;

        double power = on ? Range.clip(POWER, 0, 1) : 0;
        shooter1.setPower(power);
        shooter2.setPower(power);

        telemetry.addData("SHOOTER", on ? "ON" : "OFF");
        telemetry.addData("power", power);
        telemetry.addData("shooter1 velocity", shooter1.getVelocity());
        telemetry.addData("shooter2 velocity", shooter2.getVelocity());
        telemetry.addData("Shooter 1 current ", shooter1.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Shooter 2 current ", shooter2.getCurrent(CurrentUnit.AMPS));
        telemetry.update();
    }

    @Override
    public void stop() {
        on = false;
        if (shooter1 != null) shooter1.setPower(0);
        if (shooter2 != null) shooter2.setPower(0);
    }
}
