package org.firstinspires.ftc.teamcode.OpModes;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.teamcode.PathLib.FlowerandPark.shoothold;
import static java.util.concurrent.locks.LockSupport.park;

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

//import com.pedropathing.math.BezierPoint;
//import com.pedropathing.util.Timer;

@Autonomous(name = "One and Three", group = "Autonomous")
public class OneandThree extends CommandOpMode {

    MultipleTelemetry multipleTelemetry;

    Robot r;
    Alliance a;


    public boolean shoot = false, manual = false, field = true, hold = false, autoFlipping = false, manualFlip = false;
    public double intakeOn = 0, dist, speed = 1;
    public static double shootTarget = 1210;
    public static double shoothold = 4000;
    public static double waitfortiptwo =5000;
    //private final Timer flipUpTimer = new Timer(), autoFlipTimer = new Timer();
    public double VelAdj;
    public boolean flowerDown;

    private final PoseFactory poseFactory = PoseFactory.degrees();
/* This is all the Poses*/
private final Pose start = poseFactory.of(56.474, 7.0519, 90);
    private final Pose start_2 = poseFactory.of(29.2169, 8.3000, 180);
    private final Pose start_2Control1 = poseFactory.of(32.0284, 49.6554, 0);
    private final Pose pickup = poseFactory.of(8.8000, 8.100, 179.2849);
    private final Pose Shoot = poseFactory.of(56.986, 8.0434, 90);
    private final Pose shootControl1 = poseFactory.of(32.1549, 19.3732, 0);
    private final Pose shootSegment1Heading = poseFactory.of(56.986, 8.0434, 180);
    private final Pose shootSegment2Start = poseFactory.of(56.986, 8.0434, 180);
    private final Pose shootSegment2End = poseFactory.of(56.986, 8.0434, 90);
    private final Pose shootSegment3Heading = poseFactory.of(56.986, 8.0434, 90);
    private final Pose flower = poseFactory.of(12.7000, 46.6295, 178.7218);
    private final Pose flowerControl1 = poseFactory.of(45.1085, 45.88, 0);
    private final Pose shoot2 = poseFactory.of(56.6456, 6.7669, 90);
    private final Pose shoot2Control1 = poseFactory.of(46.6638, 46.7362, 0);
    private final Pose shoot2Segment2Heading = poseFactory.of(56.6456, 6.7669, 90);
    private final Pose park = poseFactory.of(15.4489, 94.0674, 90);
    private final Pose parkControl1 = poseFactory.of(17.1488, 41.6628, 0);
    private final Pose parkSegment1Heading = poseFactory.of(15.4489, 94.0674, 90);
    private final Pose parkSegment3Start = poseFactory.of(15.4489, 94.0674, 102.8336);
    private final Pose parkSegment3End = poseFactory.of(15.4489, 94.0674, 90);

    public Path startPath() {
        return Paths.curve(start, start_2Control1, start_2).linear(start, start_2);
    }

    public Path pickup() {
        return Paths.line(start_2, pickup).tangent();
    }

    public Path shoot() {
        return Paths.curve(pickup, shootControl1, Shoot).heading(Interpolator.piecewise().until(0.25, Interpolator.constant(shootSegment1Heading)).until(0.7673, Interpolator.linear(shootSegment2Start, shootSegment2End)).until(1, Interpolator.constant(shootSegment3Heading)));
    }

    public Path flower() {
        return Paths.curve(Shoot, flowerControl1, flower).tangent();
    }

    public Path shoot2() {
        return Paths.curve(flower, shoot2Control1, shoot2).heading(Interpolator.piecewise().until(0.5, Interpolator.tangent.reverse()).until(1, Interpolator.constant(shoot2Segment2Heading)));
    }

    public Path park() {
        return Paths.curve(shoot2, parkControl1, park).heading(Interpolator.piecewise().until(0.2494, Interpolator.constant(parkSegment1Heading)).until(0.75, Interpolator.tangent).until(1, Interpolator.linear(parkSegment3Start, parkSegment3End)));
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                r.s.near(),
                r.t.up(),
                r.i.in(),
                waitMs(shoothold),
                r.t.idle(),
                ///drive to line
                follow(r.f,startPath()),
                follow(r.f,pickup()),
                follow(r.f,shoot()),
                ///wait for tip two
                waitMs(waitfortiptwo),
                r.s.near(),
                r.t.up(),
                r.i.in(),
                waitMs(shoothold),
                r.i.idle(),
                r.t.idle(),
/// this code is removed until we are fast enough
//                r.g.down(),
//                follow(r.f, flower()),
//                r.i.in(),
//                waitMs(2000),
//                ///3rd shoot
//                follow(r.f,shoot2()),
//                r.g.up(),
//                r.s.near(),
//                r.t.up(),
//                r.i.in(),
//                waitMs(shoothold),
//                r.t.off(),
//                r.i.idle(),
/// removed to here to skip flower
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


