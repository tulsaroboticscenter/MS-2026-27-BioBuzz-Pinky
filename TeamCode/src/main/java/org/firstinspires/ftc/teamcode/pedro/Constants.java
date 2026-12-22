package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {


    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorLF");
        c.frontRightName.set("motorRF");
        c.backLeftName.set("motorLR");
        c.backRightName.set("motorRR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.7075670497623956);
        c.yPodOffset.set(-3.1739629910686826);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5623278402655604);
                Controller secondaryTranslationalForward = Controller.proportional(0.20776511130150083);
                Controller primaryTranslationalLateral = Controller.proportional(1.5473170828930611);
                Controller secondaryTranslationalLateral = Controller.proportional(0.571692317055068);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01668495560972779));
                c.brake.set(Controller.proportionalFeedforward(0.014182212268268622));

                c.headingFeedback.set(Controller.proportional(7.13696272472875));  //11.13696272472875
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0646432209723377, 0.005911808026041781));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12141274971180017, 0.05878170910553019));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011149659714132776, 0.002211923405693378));

                c.maxAchievableForwardVelocity.set(63.015668333719894);
                c.maxAchievableStrafeVelocity.set(41.03777311841989);
                c.naturalForwardDeceleration.set(37.09000539875858);
                c.naturalStrafeDeceleration.set(73.47053348163621);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}