package org.firstinspires.ftc.teamcode.PathLib;


import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Flower and Park", group = "Autonomous")
public class FlowerandPark extends CommandOpMode {


    MultipleTelemetry multipleTelemetry;

    Robot r;
    Alliance a;

    public boolean manual = false, field = true, hold = false, autoFlipping = false, manualFlip = false;
    public double intakeOn = 0, dist, speed = 1;
    public static double shootTarget = 1190;
    public static double shoothold = 4000;
    //private final Timer flipUpTimer = new Timer(), autoFlipTimer = new Timer();
    public double VelAdj;
    public boolean flowerDown;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.7384, 133.4247, -90);
    private final Pose start_2 = poseFactory.of(46.8408, 120, 90); /// Start 123.7
    private final Pose start_2Control1 = poseFactory.of(70.8494, 96.1555, 0);
    private final Pose start_2Control2 = poseFactory.of(41.026, 100.4233, 0);
    private final Pose end_of_flower = poseFactory.of(46.8408, 128, 90);
    private final Pose shootStart = poseFactory.of(46.8408, 123.6664, 0);
    private final Pose shoot = poseFactory.of(61.4658, 132.5, -95); /// 129.60
    private final Pose park = poseFactory.of(11.3397, 121.36, -180);
    private final Pose park_Control = poseFactory.of(35, 101.36, -180);
    public Path startPath() {
        return Paths.curve(start, start_2Control1, start_2Control2, start_2).tangent();///linear(start, start_2);
    }

    public Path shoot() {
        return Paths.line(start_2, shoot).linear(start_2, shoot);
    }
    public Path exitflower() {
        return Paths.line(end_of_flower, start_2).linear(end_of_flower, start_2);
    }
    public Path enterflower() {
        return Paths.line(start_2, end_of_flower).linear(start_2, end_of_flower);
    }

    public Path park() {
        return Paths.curve(shoot, park_Control,park).linear(shoot, park);
    }

    public Command autoRoutine() {
        return sequential(
                waitMs(9000),
                r.s.near(),
                r.t.up(),
                r.i.in(),
                waitMs(shoothold),
                r.t.off(),
                r.i.idle(),
                r.g.down(),
                //waitMs(300),
                r.i.in(),
                follow(r.f, startPath()),
                follow(r.f, enterflower()),
                waitMs(2000),
                follow(r.f, exitflower()),
                follow(r.f, shoot()),
                r.g.up(),
                r.s.near(),
                r.t.up(),
                r.i.in(),
                waitMs(shoothold),
                r.t.off(),
                r.i.idle(),
                follow(r.f, park())
        );
    }

//These are the Voids for the Op Mode - Past here should not change

    @Override
    public void init() {
        Scheduler.reset();
        r = new Robot(hardwareMap, a);
        r.f.setPose(start);       ///change here for starting point
        r.f.update();


        multipleTelemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);
        flowerDown = false;
        r.g.flipUp();
    }

    @Override
    public void init_loop() {
//        if (gamepad1.xWasPressed())
//            r.t.resetTurret();
    }

    @Override
    public void start() {
        //r.setShootTarget();
        //r.periodic();
        schedule(autoRoutine());
        r.s.setTarget(shootTarget);
        //r.t.setPowerZero();
        //r.t.reset();
        //r.f.manual();

        //flipUpTimer.resetTimer();
    }
    @Override
    public void loop() {

        r.periodic();
        Scheduler.execute();

        multipleTelemetry.addData("x", r.f.pose().x());
        multipleTelemetry.addData("y", r.f.pose().y());
        multipleTelemetry.addData("heading", r.f.pose().heading());
        multipleTelemetry.addData("Shoot Target", shootTarget);
        multipleTelemetry.addData("Shooter Velocity", r.s.getVelocity());
        if (r.f.currentPath() != null) {
            multipleTelemetry.addData("Current path distance remaining", r.f.distanceToEndpoint());
            multipleTelemetry.addData("Path number", r.f.pathIndex());
        }

        telemetry.update();
    }
}

