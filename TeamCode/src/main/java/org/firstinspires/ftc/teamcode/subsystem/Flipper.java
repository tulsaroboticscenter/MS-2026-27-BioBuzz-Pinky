package org.firstinspires.ftc.teamcode.subsystem;

//package org.firstinspires.ftc.teamcode.config.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config

public class Flipper {
    private Servo g;
    public static double down = .95;
    public static double up = .25;

    public Flipper(HardwareMap hardwareMap) {
        g = hardwareMap.get(Servo.class, "servoFLOWER");
    }

    public void flipDown() {
        g.setPosition(down);
    }

    public void flipUp() {
        g.setPosition(up);
    }

    public CommandBuilder up() { return Commands.instant(this::flipUp); }
    public CommandBuilder down() { return Commands.instant(this::flipDown); }

    public void toggle() {
        if (g.getPosition() == up)
            flipDown();
        else
            flipUp();
    }

    public boolean isDown() {
        return g.getPosition() == down;
    }

}

