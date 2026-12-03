package org.firstinspires.ftc.teamcode.simple1.hardware;

import static org.firstinspires.ftc.teamcode.simple1.Globals.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/*
 * simple1 hardware - one instance for the whole app (RobotHardware.getInstance()).
 * Same device names as simple/SimpleHardware (drive motors + navX are set up by pedro/Constants).
 *
 *   Expansion Hub  intake, feeder, shooter1, shooter2   flap, servo2, hood1, hood2, adjust, turret1, turret2
 *   Control Hub    b1, b2, b3, b4   (limit1 / limit2 are not used - POLLEN only)
 *
 * Bulk caching is MANUAL: call clearBulkCache() once at the start of every loop.
 */
public class RobotHardware {

    private static RobotHardware instance = null;

    public static RobotHardware getInstance() {
        if (instance == null) instance = new RobotHardware();
        return instance;
    }

    public DcMotorEx intake, feeder, shooter1, shooter2;
    public Servo flap, servo2, hood1, hood2, adjust, turret1, turret2;
    public DigitalChannel b1, b2, b3, b4;
    public VoltageSensor voltageSensor;
    private List<LynxModule> hubs;

    public void init(HardwareMap hw) {
        hubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        intake = motor(hw, "intake", DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);
        feeder = motor(hw, "feeder", DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);
        shooter1 = motor(hw, "shooter1", SHOOTER1_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD,
                DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2 = motor(hw, "shooter2", SHOOTER2_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD,
                DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flap = hw.get(Servo.class, "flap");
        servo2 = hw.get(Servo.class, "servo2");
        hood1 = hw.get(Servo.class, "hood1");
        hood2 = hw.get(Servo.class, "hood2");
        adjust = hw.get(Servo.class, "adjust");
        turret1 = hw.get(Servo.class, "turret1");
        turret2 = hw.get(Servo.class, "turret2");

        b1 = beam(hw, "b1");
        b2 = beam(hw, "b2");
        b3 = beam(hw, "b3");
        b4 = beam(hw, "b4");


        voltageSensor = hw.voltageSensor.iterator().next();
    }

    private static DcMotorEx motor(HardwareMap hw, String name, DcMotorSimple.Direction dir, DcMotor.ZeroPowerBehavior zpb) {
        DcMotorEx m = hw.get(DcMotorEx.class, name);
        m.setDirection(dir);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(zpb);
        return m;
    }

    private static DigitalChannel beam(HardwareMap hw, String name) {
        DigitalChannel d = hw.get(DigitalChannel.class, name);
        d.setMode(DigitalChannel.Mode.INPUT);
        return d;
    }

    public void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    // ==================== BEAMS ====================
    public boolean isB1Broken() { return b1.getState() != B1_BROKEN_WHEN_LOW; }
    public boolean isB2Broken() { return b2.getState() != B2_BROKEN_WHEN_LOW; }
    public boolean isB3Broken() { return b3.getState() != B3_BROKEN_WHEN_LOW; }
    public boolean isB4Broken() { return b4.getState() != B4_BROKEN_WHEN_LOW; }

    // ==================== SHOOTER ====================
    public double getShooter1Velocity() { return SHOOTER1_ENCODER_REVERSED ? -shooter1.getVelocity() : shooter1.getVelocity(); }
    public double getShooter2Velocity() { return SHOOTER2_ENCODER_REVERSED ? -shooter2.getVelocity() : shooter2.getVelocity(); }

    // ==================== SERVOS ====================
    /** hood2 faces the other way, so it gets the mirror (1 - position). */
    public void setHood(double position) {
        position = Range.clip(position, 0, 1);
        hood1.setPosition(position);
        hood2.setPosition(Range.clip(1 - position + HOOD2_TRIM, 0, 1));
    }

    public void setTurret(double position) {
        position = Range.clip(position, 0, 1);
        turret1.setPosition(position);
        turret2.setPosition(position);
    }
}
