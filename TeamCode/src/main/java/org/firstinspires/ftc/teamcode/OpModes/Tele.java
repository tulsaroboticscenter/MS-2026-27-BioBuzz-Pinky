package org.firstinspires.ftc.teamcode.OpModes;

//package org.firstinspires.ftc.teamcode.opmode;

import static org.firstinspires.ftc.teamcode.subsystem.Shooter.far;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
//import com.pedropathing.math.BezierPoint;
//import com.pedropathing.util.Timer;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Config

public class Tele extends CommandOpMode {



    MultipleTelemetry multipleTelemetry;

    Robot r;
    final Alliance a;

    public boolean shoot = false, manual = false, field = true, hold = false, autoFlipping = false, manualFlip = false;
    public double intakeOn = 0, dist, speed = 1;
    public static double shootTarget = 1200;
    //private final Timer flipUpTimer = new Timer(), autoFlipTimer = new Timer();
    public double VelAdj;
    public boolean flowerDown;
    public Tele(Alliance alliance) {
        a = alliance;
    }

    @Override
    public void init() {
        r = new Robot(hardwareMap, a);
//        r.f.setStartingPose(defaultPose);
//        r.t.setPowerZero();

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
        r.setShootTarget();
        r.periodic();
        //r.t.setPowerZero();
        //r.t.reset();
        r.f.manual();

        //flipUpTimer.resetTimer();
    }

    @Override
    public void loop() {
        r.periodic();
        Pose robotPose = r.f.pose();

        r.s.setTarget(shootTarget+VelAdj);

        if (gamepad1.squareWasPressed()) {
            shootTarget = 1200;
            VelAdj = 0;
        }
        if (gamepad1.circleWasPressed()) {
            shootTarget = 1400;
            VelAdj = 0;
        }
        if (gamepad1.crossWasPressed()){
            shootTarget = 0;
            VelAdj = 0;
        }


        if (gamepad1.right_trigger > .25) {
            r.t.TransferUp();
            r.i.spinIn();

        } else if (gamepad1.left_trigger > .25) {
            r.t.TransferOut();
            r.i.spinOut();
        } else {
            r.t.TransferOff();
            if (gamepad1.right_bumper) {
                r.i.spinIn();
            }else {
                r.i.spinOff();
            }
        }

        if (gamepad1.dpadDownWasPressed()) {
                VelAdj= VelAdj - 20;
                // rpmLED = rpmLED - .02;


        }
        if (gamepad1.dpadUpWasPressed()) {
                VelAdj=VelAdj + 20;
                // rpmLED = rpmLED + .02;



        }
        if ( gamepad1.leftBumperWasPressed()){
                flowerDown = !flowerDown;

    }
        if (flowerDown) {
            r.g.flipDown();
        }else{
            r.g.flipUp();
        }
        if (gamepad1.optionsWasPressed()){
            field = !field;}

        if (gamepad1.psWasPressed()){
            //Sets pose by wall, center tile facing out as new home
            Pose psPose = new Pose(9,92,Math.toRadians(0));
            r.f.setPose(psPose);
        }

        if (!hold)      // I think hold mode is obslete
            if (field) {
                DrivePowers powers = ManualDrive.fieldCentric(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        r.f.pose().heading()
                );
                r.f.manual(powers);
            }else {
                r.f.manual(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x
                );
            }

                    /// this is for the SetShootTarget
        if (gamepad2.dpad_left) {
            Robot.isRightTilt = false;
        } else if (gamepad2.dpad_right) {
            Robot.isRightTilt = true;
        }
/*



        if (gamepad1.rightBumperWasPressed())
            if (intakeOn == 1)
                intakeOn = 0;
            else
                intakeOn = 1;

        if (gamepad1.dpadDownWasPressed())
            if (intakeOn == 2)
                intakeOn = 0;
            else
                intakeOn = 2;

        if (intakeOn == 1)
            r.i.spinIn();
        else if (intakeOn == 2)
            r.i.spinOut();
        else
            r.i.spinOff();

        if (shoot) {
            r.s.on();
            r.t.up();

            if (manual) {
                //r.t.manual(-gamepad1.right_trigger + gamepad1.left_trigger);
                r.s.setTarget(shootTarget);
            } else {
//                dist = r.getShootTarget().distanceFrom(r.f.getPose());
                boolean close = r.f.getPose().getY() > 48;
//                r.s.forDistance(dist, close);
                r.s.forPose(r.f.getPose(), r.getShootTarget(), close);
                r.t.face(r.getShootTarget(), r.f.getPose());
                r.t.automatic();
            }
        } else {
            r.s.off();
            r.t.off();
        }

        if (gamepad1.aWasPressed())
            if (manualFlip) {
                flipUpTimer.resetTimer();
                r.g.toggle();
                autoFlipping = false;
            } else {
                autoFlipping = true;
                autoFlipTimer.resetTimer();
            }

        if (!manualFlip && autoFlipping && shoot) {
            if (autoFlipTimer.getElapsedTimeSeconds() > 1.9) {
                r.g.flipDown();
                autoFlipping = false;
            } else if (autoFlipTimer.getElapsedTimeSeconds() > 1.6)
                r.g.flipUp();
            else if (autoFlipTimer.getElapsedTimeSeconds() > 1.25)
                r.g.flipDown();
            else if (autoFlipTimer.getElapsedTimeSeconds() > 1)
                r.g.flipUp();
            else if (autoFlipTimer.getElapsedTimeSeconds() > .7)
                r.g.flipDown();
            else if (autoFlipTimer.getElapsedTimeSeconds() > .55)
                r.g.flipUp();
            else if (autoFlipTimer.getElapsedTimeSeconds() > 0.25)
                r.g.flipDown();
            else if (autoFlipTimer.getElapsedTimeSeconds() > 0)
                r.g.flipUp();
        } else {
            if (!r.g.isDown() && !manualFlip)
                r.g.flipDown();
        }


        if (gamepad1.leftStickButtonWasPressed())
            manualFlip = !manualFlip;

        if (gamepad1.bWasPressed())
            shoot = !shoot;

        if (gamepad1.dpadUpWasPressed()) {
            if (r.a.equals(Alliance.BLUE)) {
                r.f.setPose(new Pose(8, 6.25, Math.toRadians(0)).mirror());
            } else {
                r.f.setPose(new Pose(8, 6.25, Math.toRadians(0)));
            }
        }

        if (gamepad1.dpadLeftWasPressed())
            manual = !manual;

        if (gamepad1.dpadRightWasPressed())
            field = !field;

        if (gamepad1.yWasPressed()) {
            hold = !hold;

            if (hold) {
                r.f.holdPoint(new BezierPoint(r.f.getPose()), r.f.getHeading(), false);
            } else {
                r.f.startTeleopDrive();
            }
        }

        if (gamepad1.xWasPressed())
            r.t.resetTurret();

        if (gamepad1.left_bumper)
            speed = 0.5;
        else
            speed = 1.0;
 */


        multipleTelemetry.addData("LoopTime Hz", r.getLoopTimeHz());
        multipleTelemetry.addData("Robot X", robotPose.x());
        multipleTelemetry.addData("Robot Y", robotPose.y());
        multipleTelemetry.addData("Robot Y", Math.toDegrees(robotPose.heading()));
        multipleTelemetry.addData("Shoot Target", shootTarget);
        multipleTelemetry.addLine();
        //multipleTelemetry.addData("Follower Pose", r.f.getPose().toString());
        multipleTelemetry.addData("Shooter Velocity", r.s.getVelocity());
        multipleTelemetry.addData("Shooter Target", r.s.getTarget());
        multipleTelemetry.addData("Current Adj", VelAdj);
        multipleTelemetry.addData("Shooter Distance", dist);
        //multipleTelemetry.addData("Turret Yaw", r.t.getYaw());
        //multipleTelemetry.addData("Turret Target", r.t.getTurretTarget());
        //multipleTelemetry.addData("Turret Ticks", r.t.getTurret());
        multipleTelemetry.addData("Shooter On", shoot);
        multipleTelemetry.addData("Distance from Target", dist);
        multipleTelemetry.addData("Field Centric", field);
        multipleTelemetry.addData("Hold Position", hold);
        multipleTelemetry.update();
    }


    @Override
    public void stop() {
        r.saveEnd();
    }
}
