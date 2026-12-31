package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.UltrasonicSensor;

public class NectarMag {
    private final UltrasonicSensor nectarMag;

    public NectarMag(HardwareMap hardwareMap) {
        nectarMag = hardwareMap.get(UltrasonicSensor.class, "Nectar Mag");
    }

    public boolean isLoaded() {
        double level = nectarMag.getUltrasonicLevel();
        return level >= 0 && level < 15;
    }

    public boolean Check() {
        return isLoaded();
    }

    public Command check() {
        return instant(this::Check);
    }
}
