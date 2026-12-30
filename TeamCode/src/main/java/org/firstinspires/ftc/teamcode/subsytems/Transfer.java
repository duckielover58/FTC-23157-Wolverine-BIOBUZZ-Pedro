package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private final DcMotorEx transfer;

    public Transfer(HardwareMap hardwareMap) {
        transfer = hardwareMap.get(DcMotorEx.class, "Transfer");
    }

    public void Spin() {
        transfer.setPower(1);
    }

    public void Reverse() {
        transfer.setPower(-1);
    }

    public void StopTransfer() {
        transfer.setPower(0);
    }

    public Command spin() {
        return instant(this::Spin);
    }

    public Command reverse() {
        return instant(this::Reverse);
    }

    public Command stopTransfer() {
        return instant(this::StopTransfer);
    }

}
