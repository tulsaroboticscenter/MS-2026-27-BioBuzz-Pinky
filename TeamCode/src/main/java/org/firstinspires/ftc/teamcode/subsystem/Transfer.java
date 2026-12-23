package org.firstinspires.ftc.teamcode.subsystem;

//package org.firstinspires.ftc.teamcode.config.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class Transfer {
    private final DcMotorEx t;
    public static double off = 0;
    public static double idle = 0.5;
    public static double up = 1;
    public static double out = -1;


    public Transfer(HardwareMap hardwareMap) {
        t = hardwareMap.get(DcMotorEx.class, "motorFeeder");
        t.setDirection(DcMotorSimple.Direction.REVERSE);
        set(0);
    }

    public void set(double power) {
        t.setPower(power);
    }

    public void TransferUp() {
        set(up);
    }

    public void TransferOut() {
        set(out);
    }

    public void TransferOff() {
        set(off);
    }

    public void TransferIdle() {
        set(idle);
    }

    public CommandBuilder off() {
        return Commands.instant(() -> set(off));
    }

    public CommandBuilder up() {
        return Commands.instant(() -> set(up));
    }

    public CommandBuilder out() {
        return Commands.instant(() -> set(out));
    }

    public CommandBuilder idle() {
        return Commands.instant(this::TransferIdle);
    }

    public CommandBuilder toggleIn() {
        return Commands.instant(() -> {
            if (t.getPower() != 0)
                TransferOff();
            else
                TransferUp();
        });
    }

    public CommandBuilder toggleOut() {
        return Commands.instant(() -> {
            if (t.getPower() != 0)
                TransferOff();
            else
                TransferOut();
        });
    }

    public String getCurrent() {
        return "Transfer Motor: " + t.getCurrent(CurrentUnit.AMPS);
    }
}