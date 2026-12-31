package org.firstinspires.ftc.teamcode;

//package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
//import com.pedropathing.util.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.*;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Alliance;
import com.pedropathing.api.PoseFactory;
//import org.firstinspires.ftc.teamcode.config.vision.Limelight;

import java.util.List;

import static com.pedropathing.ivy.groups.Groups.sequential;

public class Robot {
    public final Intake i;
    //public final Limelight l;
    public final Shooter s;
    public final Flipper g;
    public final Transfer t;
    public final Follower f;
    public Alliance a;

    public static boolean isRightTilt = false;
    //private final Timer loop = new Timer();
    public double loops = 0, lastLoop = 0, loopTime = 0;
    public static Pose defaultPose = new Pose(8 + 24, 6.25 + 24, 0);
    public static Pose shootTarget = new Pose(6, 144 - 6, 0);

    public Robot(HardwareMap h, Alliance a) {
        this.a = a;
        i = new Intake(h);
        //l = new Limelight(h, a);
        s = new Shooter(h);
        g = new Flipper(h);
        t = new Transfer(h);
        f = Constants.create(h);




        setShootTarget();

        periodic();
    }

    public void periodic() {
        setShootTarget();

//        if (loop.getElapsedTime() % 10 == 0) {
//            hub.clearBulkCache();
//        }


        //d.periodic();
        f.update();
        //t.periodic();
        s.periodic();
    }

    public void saveEnd() {
        defaultPose = f.pose();
    }


    public void setShootTarget() {
        if (a == Alliance.RED) { /// replace  placeholder Hive coordinates (36, 92, 108) with real field measurements
            shootTarget = isRightTilt
                    ? new Pose(144.0 - 36, 92, 0)
                    : new Pose(144.0 - 36, 108, 0);
        } else {
            shootTarget = isRightTilt
                    ? new Pose(36,92,0) /// Blue right-tilted cell
                    : new Pose(36, 108, 0); /// Blue left tilted cell
        }
    }

    public Pose getShootTarget() {
        return shootTarget;
    }

    public CommandBuilder shoot() {
        return sequential(
                i.in(),
                t.up()
        );
    }

    public CommandBuilder intake() {
        return sequential(
                i.in()

        );
    }

    public String getCurrent() {
        return i.getCurrent() + "/n" + s.getLeftCurrent() + "/n" + s.getRightCurrent() + "/n" + t.getCurrent();
    }

    public double getLoopTimeMs() {
        return loopTime;
    }

    public double getLoopTimeHz() {
        return 1000 / loopTime;
    }
}