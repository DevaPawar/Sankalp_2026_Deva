package org.firstinspires.ftc.teamcode.simple;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.ADJUST_MAX_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.ADJUST_MIN_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.B1_BROKEN_WHEN_LOW;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.B2_BROKEN_WHEN_LOW;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.B3_BROKEN_WHEN_LOW;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.HOOD2_TRIM;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.HOOD_MAX_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.HOOD_MIN_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.LIMIT1_PRESSED_WHEN_LOW;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.LIMIT2_PRESSED_WHEN_LOW;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOTER1_ENCODER_REVERSED;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOTER1_REVERSED;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOTER2_ENCODER_REVERSED;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOTER2_REVERSED;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.TURRET_MAX_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.TURRET_MIN_POS;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/*
 * Every motor, servo and sensor on the robot (except the drive motors + navX,
 * which Pedro Pathing sets up in pedro/Constants).
 *
 * The names in quotes must match the robot configuration on the Driver Station.
 *
 *   Control Hub   limit1, limit2, b1, b2, b3   (digital sensors)
 *   Expansion Hub intake, feeder, shooter1, shooter2   (motors)
 *                 flap, servo2, hood1, hood2, adjust, turret1, turret2   (servos)
 */
public class SimpleHardware {

    public DcMotorEx intake, feeder;
    public DcMotorEx shooter1, shooter2;
    public Servo flap, servo2, hood1, hood2, adjust, turret1, turret2;
    public DigitalChannel limit1, limit2, b1, b2, b3;
    public VoltageSensor voltageSensor;

    public void init(HardwareMap hardwareMap) {
        // ---------- intake + feeder ----------
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        feeder.setDirection(DcMotorSimple.Direction.FORWARD);
        feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---------- shooter ----------
        // RUN_WITHOUT_ENCODER because WE run the speed control (PIDF), not the hub.
        // The encoders still count, so we can still read the velocity.
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast, don't brake the flywheel
        if (SHOOTER1_REVERSED) {
            shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (SHOOTER2_REVERSED) {
            shooter2.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            shooter2.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        // ---------- servos ----------
        hood1 = hardwareMap.get(Servo.class, "hood1");
        hood2 = hardwareMap.get(Servo.class, "hood2");
        adjust = hardwareMap.get(Servo.class, "adjust");
        flap = hardwareMap.get(Servo.class, "flap");
        servo2 = hardwareMap.get(Servo.class, "servo2");
        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");

        // ---------- sensors ----------
        limit1 = hardwareMap.get(DigitalChannel.class, "limit1");
        limit2 = hardwareMap.get(DigitalChannel.class, "limit2");
        b1 = hardwareMap.get(DigitalChannel.class, "b1");
        b2 = hardwareMap.get(DigitalChannel.class, "b2");
        b3 = hardwareMap.get(DigitalChannel.class, "b3");
        limit1.setMode(DigitalChannel.Mode.INPUT);
        limit2.setMode(DigitalChannel.Mode.INPUT);
        b1.setMode(DigitalChannel.Mode.INPUT);
        b2.setMode(DigitalChannel.Mode.INPUT);
        b3.setMode(DigitalChannel.Mode.INPUT);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    // ==================== SENSORS ====================
    // getState() is true or false. Depending on the sensor, "broken" / "pressed" can be either one,
    // so the *_WHEN_LOW settings say which one it is.

    public boolean isB1Broken() {
        return b1.getState() != B1_BROKEN_WHEN_LOW;
    }

    public boolean isB2Broken() {
        return b2.getState() != B2_BROKEN_WHEN_LOW;
    }

    public boolean isB3Broken() {
        return b3.getState() != B3_BROKEN_WHEN_LOW;
    }

    public boolean isLimit1Pressed() {
        return limit1.getState() != LIMIT1_PRESSED_WHEN_LOW;
    }

    public boolean isLimit2Pressed() {
        return limit2.getState() != LIMIT2_PRESSED_WHEN_LOW;
    }

    // ==================== SHOOTER ====================

    public void setShooterPower(double power) {
        shooter1.setPower(power);
        shooter2.setPower(power);
    }

    /** shooter1 speed in ticks per second (positive when spinning the right way). */
    public double getShooter1Velocity() {
        if (SHOOTER1_ENCODER_REVERSED) {
            return -shooter1.getVelocity();
        }
        return shooter1.getVelocity();
    }

    /** shooter2 speed in ticks per second (positive when spinning the right way). */
    public double getShooter2Velocity() {
        if (SHOOTER2_ENCODER_REVERSED) {
            return -shooter2.getVelocity();
        }
        return shooter2.getVelocity();
    }

    // ==================== SERVOS ====================

    /** hood1 gets the position, hood2 gets the mirror (1 - position) because it faces the other way. */
    public void setHood(double position) {
        position = Range.clip(position, HOOD_MIN_POS, HOOD_MAX_POS);
        hood1.setPosition(position);
        hood2.setPosition(Range.clip(1 - position + HOOD2_TRIM, 0, 1));
    }

    public void setAdjust(double position) {
        adjust.setPosition(Range.clip(position, ADJUST_MIN_POS, ADJUST_MAX_POS));
    }

    /** Both turret servos get the same position. */
    public void setTurret(double position) {
        position = Range.clip(position, TURRET_MIN_POS, TURRET_MAX_POS);
        turret1.setPosition(position);
        turret2.setPosition(position);
    }
}
