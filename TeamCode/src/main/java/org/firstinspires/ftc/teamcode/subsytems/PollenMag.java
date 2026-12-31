package org.firstinspires.ftc.teamcode.subsytems;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.UltrasonicSensor;
public class PollenMag {
    private final UltrasonicSensor pollenMag;

    public PollenMag(HardwareMap hardwareMap) {
        pollenMag = hardwareMap.get(UltrasonicSensor.class, "Pollen Mag");
    }

    public boolean isLoaded() {
        double level = pollenMag.getUltrasonicLevel();
        return level >= 0 && level < 15;
    }

    public boolean Check() {
        return isLoaded();
    }

    public Command check() {
        return instant(this::Check);
    }


}
