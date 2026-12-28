package org.firstinspires.ftc.teamcode.OpModes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.subsystem.Shooter.far;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
//import com.pedropathing.math.BezierPoint;
//import com.pedropathing.util.Timer;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.Alliance;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "1 and Park", group = "Autonomous")
public class OneandPark extends CommandOpMode {

    MultipleTelemetry multipleTelemetry;

    Robot r;
    Alliance a;


    public boolean shoot = false, manual = false, field = true, hold = false, autoFlipping = false, manualFlip = false;
    public double intakeOn = 0, dist, speed = 1;
    public static double shootTarget = 1190;
    public static double shoothold = 5000;
    //private final Timer flipUpTimer = new Timer(), autoFlipTimer = new Timer();
    public double VelAdj;
    public boolean flowerDown;

    private final PoseFactory poseFactory = PoseFactory.degrees();
/* This is all the Poses*/
    private final Pose start = poseFactory.of(9, 78, 90);
    private final Pose path1 = poseFactory.of(10.0828, 105.8129, 90);

    private final Pose oneandThree = poseFactory.of(56, 8, 90);
    private final Pose park = poseFactory.of(16.0878, 91.4309, 88.0965);
    private final Pose parkControl1 = poseFactory.of(15.004, 58.8195, 0);


    //This is all the Paths
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }
    public Path park() {
        return Paths.curve(oneandThree, parkControl1, park).tangent();
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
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
        r.f.setPose(oneandThree);       ///change here for starting point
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
