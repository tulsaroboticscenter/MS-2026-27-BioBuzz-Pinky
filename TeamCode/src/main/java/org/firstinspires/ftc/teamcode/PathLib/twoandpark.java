package org.firstinspires.ftc.teamcode.PathLib;
import static com.pedropathing.api.Paths.*;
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
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Two and Park", group = "Autonomous")
public class twoandpark extends CommandOpMode {


    MultipleTelemetry multipleTelemetry;

    Robot r;
    Alliance a;


    public boolean manual = false, field = true, hold = false, autoFlipping = false, manualFlip = false;
    public double intakeOn = 0, dist, speed = 1;
    public static double shootTarget = 1190;
    public static double shoothold = 4000;
    public static double flowertime = 3000; /// Need to test
    //private final Timer flipUpTimer = new Timer(), autoFlipTimer = new Timer();
    public double VelAdj;
    public boolean flowerDown;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose flower = poseFactory.of(11.8864, 46.4676, 180);
    private final Pose flowerControl1 = poseFactory.of(44.0132, 43.3867, 0);
    private final Pose flowerSegment1Start = poseFactory.of(11.8864, 46.4676, 90);
    private final Pose flowerSegment1End = poseFactory.of(11.8864, 46.4676, 180);
    private final Pose flowerSegment2Heading = poseFactory.of(11.8864, 46.4676, 180);
    private final Pose shoot2 = poseFactory.of(59.6176, 129.4819, -90);
    private final Pose shoot2Control1 = poseFactory.of(28.8662, 111.3037, 0);
    private final Pose shoot2Segment1Start = poseFactory.of(59.6176, 129.4819, 180);
    private final Pose shoot2Segment1End = poseFactory.of(59.6176, 129.4819, -90);
    private final Pose shoot2Segment2Start = poseFactory.of(59.6176, 129.4819, -90);
    private final Pose shoot2Segment2End = poseFactory.of(59.6176, 129.4819, -90);
    private final Pose flower2 = poseFactory.of(46.8325, 128.4134, 90);
    private final Pose flower2Control1 = poseFactory.of(53.3092, 80.0537, 0);
    private final Pose flower2Segment1Start = poseFactory.of(46.8325, 128.4134, -90);
    private final Pose flower2Segment1End = poseFactory.of(46.8325, 128.4134, 90);
    private final Pose flower2Segment2Heading = poseFactory.of(46.8325, 128.4134, 90);
    private final Pose park = poseFactory.of(13.3972, 116.9095, 180);
    private final Pose parkControl1 = poseFactory.of(30.5823, 123.411, 0);
    private final Pose parkSegment1Start = poseFactory.of(13.3972, 116.9095, 90);
    private final Pose parkSegment1End = poseFactory.of(13.3972, 116.9095, 180);
    private final Pose parkSegment2Start = poseFactory.of(13.3972, 116.9095, 180);
    private final Pose parkSegment2End = poseFactory.of(13.3972, 116.9095, 180);

    public Path flower() {
        return Paths.curve(start, flowerControl1, flower).heading(Interpolator.piecewise().until(0.518, Interpolator.linear(flowerSegment1Start, flowerSegment1End)).until(1, Interpolator.constant(flowerSegment2Heading)));
    }

    public Path shoot2() {
        return Paths.curve(flower, shoot2Control1, shoot2).heading(Interpolator.piecewise().until(0.8525, Interpolator.linear(shoot2Segment1Start, shoot2Segment1End)).until(1, Interpolator.linear(shoot2Segment2Start, shoot2Segment2End)));
    }

    public Path flower2() {
        return Paths.curve(shoot2, flower2Control1, flower2).heading(Interpolator.piecewise().until(0.8, Interpolator.linear(flower2Segment1Start, flower2Segment1End)).until(1, Interpolator.constant(flower2Segment2Heading)));
    }

    public Path park() {
        return Paths.curve(flower2, parkControl1, park).heading(Interpolator.piecewise().until(0.9999, Interpolator.linear(parkSegment1Start, parkSegment1End)).until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }

    public Command autoRoutine() {
        return sequential(
                waitMs(shoothold),
                r.s.near(),
                r.t.up(),
                r.i.in(),
                waitMs(shoothold),
                follow(r.f, flower()),
                r.t.up(),
                r.i.in(),
                r.g.down(),
                waitMs(flowertime),
                /// r.g.up(), this might need to go here
                follow(r.f, shoot2()),
                r.g.up(), /// And not here, need to test
                r.s.near(),
                r.t.up(),
                r.i.in(),
                waitMs(shoothold),
//                r.t.off(),
//                r.i.off(),
                follow(r.f, flower2()),
                r.t.up(),
                r.i.in(),
                r.g.down(),
                waitMs(flowertime),
                r.t.off(),
                r.i.idle(),
                follow(r.f, park())


        );
    }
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
