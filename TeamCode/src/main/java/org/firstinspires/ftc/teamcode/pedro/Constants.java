package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.imu.NavxIMU;

/*
 * Pedro Pathing 3.0 constants for the Final robot.
 *
 * Drivetrain - Mecanum, motor names from FinalHardware (fl, fr, bl, br)
 * Localizer  - Two Wheel (forward + strafe dead wheel) with navX heading
 * Algorithm  - Foresight
 *
 * Tuning order (Tuning OpMode on the Driver Hub / Panels):
 *   1. Mecanum Tuner    -> paste into drivetrainConfig
 *   2. Two Wheel Tuner  -> paste into localizerConfig (keep c.imu.set(new NavxIMU()))
 *   3. Foresight Tuner  -> paste into foresightConfig
 *   4. Tests            -> Localization / Line / Curve / Hold to check
 *
 * Everything marked DEFAULT is a starting value only, it must be replaced by the tuner.
 */
public class Constants {

    public static Follower create(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), algorithm());
    }

    public static Drivetrain drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap h) {
        return new TwoWheelLocalizer(h, localizerConfig);
    }

    public static Foresight algorithm() {
        return new Foresight(foresightConfig);
    }

    //TODO Drivetrain (same names and directions as the old FinalHardware)
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {

                c.frontLeftName.set("fl");
                c.frontRightName.set("fr");
                c.backLeftName.set("bl");
                c.backRightName.set("br");
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

                c.manualBrakeMode.set(true);
            }
    );

    //TODO Localizer - Two Wheel + navX
    // Dead wheels are read through the encoder port of a motor, so the pod names are the
    // motor names whose encoder port each pod is plugged into. Change these to match the wiring.
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("br");
        c.yPodName.set("fr");
        c.imuName.set("navx");
        c.xPodOffset.set(-2.0695945076);   // Pod Offset Validation 2026-12-01: avg of 6 trials (runs 3+4, sd 0.09), X sign fixed, ruler ~1.5 in, was 0.9189408513048847
        c.yPodOffset.set(-6.0112709567);   // Pod Offset Validation 2026-12-01: converged (corr +0.04), ruler -6 behind, was -0.5650023368060171
        c.forwardTicksToInches.set(7.2192359155E-4);   // Ticks Per Inch Validation 2026-12-01: avg of 5 x 48 in, spread 0.18 % (was 7.266097973807163E-4)
        c.strafeTicksToInches.set(7.2716873243E-4);    // Ticks Per Inch Validation 2026-12-01: avg of 5 x 48 in, spread 0.17 % (was 7.348061601771524E-4)
        c.xPodDirection.set(Encoder.REVERSE);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new NavxIMU());
    });
    //TODO Foresight - replace the whole block with the Foresight Tuner output
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.32900309557057456);
                Controller secondaryTranslationalForward = Controller.proportional(0.12155785268870517);
                Controller primaryTranslationalLateral = Controller.proportional(0.6829112851919988);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2523174721528301);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011394923634594224));
                c.brake.set(Controller.proportionalFeedforward(0.00968568508940509));

                c.headingFeedback.set(Controller.proportional(1.427507960110867));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.010355965845673146, -1.561055102567542E-4));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08252196731316461, 0.011944901316690008));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0032473091255937826, 0.004367293399545837));

                c.maxAchievableForwardVelocity.set(81.7570338280813);
                c.maxAchievableStrafeVelocity.set(61.13027873950481);
                c.naturalForwardDeceleration.set(33.97919434076063);
                c.naturalStrafeDeceleration.set(78.83729814028017);
            }
    );
}
