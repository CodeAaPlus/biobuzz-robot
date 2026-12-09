package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("br");
        c.rightEncoderName.set("bl");
        c.strafeEncoderName.set("fl");
        c.leftPodY.set(7.237422549459654);
        c.rightPodY.set(-7.444426463203305);
        c.strafePodX.set(-4.031615813163594);
        c.forwardTicksToInches.set(0.0020196334617434324);
        c.strafeTicksToInches.set(0.002011397921555481);
        c.turnTicksToRadians.set(0.0019084901108613252);
        c.leftEncoderDirection.set(Encoder.FORWARD);
        c.rightEncoderDirection.set(Encoder.FORWARD);
        c.strafeEncoderDirection.set(Encoder.FORWARD);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.28409440278331793);
                Controller secondaryTranslationalForward = Controller.proportional(0.10496529068618554);
                Controller primaryTranslationalLateral = Controller.proportional(1.114279667790415);
                Controller secondaryTranslationalLateral = Controller.proportional(0.4116965631474775);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012299843344031607));
                c.brake.set(Controller.proportionalFeedforward(0.010454866842426865));

                c.headingFeedback.set(Controller.proportional(2.010692688507291));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.039903787424975856, 0.005152981986263437));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07226523671396327, 0.052797008810804846));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013121467470583311, 0.0013723449184779397));

                c.maxAchievableForwardVelocity.set(84.72917696215737);
                c.maxAchievableStrafeVelocity.set(66.162402377155);
                c.naturalForwardDeceleration.set(57.42714657001695);
                c.naturalStrafeDeceleration.set(83.88168114770512);
            }
    );

}
