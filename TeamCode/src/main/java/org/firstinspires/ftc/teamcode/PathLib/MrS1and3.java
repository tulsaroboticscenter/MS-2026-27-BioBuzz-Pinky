package org.firstinspires.ftc.teamcode.PathLib;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class MrS1and3 {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose oneandThree = poseFactory.of(56, 8, 90);
    private final Pose starttoPrePick = poseFactory.of(20.625, 12.4167, 240);
    private final Pose starttoPrePickControl1 = poseFactory.of(37.215, 44.7032, 0);
    private final Pose linepickupStart = poseFactory.of(20.625, 12.4167, 240);
    private final Pose linepickup = poseFactory.of(9.1674, 11.5257, 260);
    private final Pose backtoShoot2 = poseFactory.of(53.4053, 11.6081, 77.5306);
    private final Pose backtoShoot2Control1 = poseFactory.of(64.1832, 60.3472, 0);
    private final Pose gotoFlowerStart = poseFactory.of(53.4053, 11.6081, 90);
    private final Pose gotoFlower = poseFactory.of(15.9291, 46.8457, 180);
    private final Pose backtoshoot3Start = poseFactory.of(15.9291, 46.8457, 180);
    private final Pose backtoshoot3 = poseFactory.of(53.2841, 12.0113, 85);
    private final Pose park = poseFactory.of(16.0878, 91.4309, 88.0965);
    private final Pose parkControl1 = poseFactory.of(15.004, 58.8195, 0);

    public Path starttoPrePick() {
        return Paths.curve(oneandThree, starttoPrePickControl1, starttoPrePick).linear(oneandThree, starttoPrePick);
    }

    public Path linepickup() {
        return Paths.line(linepickupStart, linepickup).linear(linepickupStart, linepickup);
    }

    public Path backtoShoot2() {
        return Paths.curve(linepickup, backtoShoot2Control1, backtoShoot2).reverseTangent();
    }

    public Path gotoFlower() {
        return Paths.line(gotoFlowerStart, gotoFlower).linear(gotoFlowerStart, gotoFlower);
    }

    public Path backtoshoot3() {
        return Paths.line(backtoshoot3Start, backtoshoot3).linear(backtoshoot3Start, backtoshoot3);
    }

    public Path park() {
        return Paths.curve(backtoshoot3, parkControl1, park).tangent();
    }
}
