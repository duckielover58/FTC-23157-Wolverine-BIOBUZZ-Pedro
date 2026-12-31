package org.firstinspires.ftc.teamcode.TestAutosONLY;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsytems.PollenFlywheel;
import org.firstinspires.ftc.teamcode.subsytems.PollenTurret;
import org.firstinspires.ftc.teamcode.subsytems.Transfer;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.HOOD_INITIAL_OFFSET;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

final class BottomShooter {
    private final PollenFlywheel flywheel;
    private final PollenTurret turret;
    private final Servo hood;
    private final Transfer transfer;
    private double target;

    BottomShooter(HardwareMap hardwareMap) {
        flywheel = new PollenFlywheel(hardwareMap);
        turret = new PollenTurret(hardwareMap);
        hood = hardwareMap.get(Servo.class, "Pollen Hood");
        transfer = new Transfer(hardwareMap);
    }

    Command shootingSequence(Pose from, double hiveX, double hiveY, double ticksPerSecond) {
        double bearing = Math.atan2(hiveY - from.y(), hiveX - from.x());
        double angle = (Math.toDegrees(bearing - from.heading()) + 360) % 360;
        return shootingSequence(angle, ticksPerSecond);
    }

    Command shootingSequence(double angle, double ticksPerSecond) {
        return sequential(
                instant(() -> {
                    turret.targetPosition(angle);
                    hood.setPosition(HOOD_INITIAL_OFFSET);
                    target = ticksPerSecond;
                }),
                waitMs(1500),
                transfer.spin(),
                waitMs(1000),
                instant(this::stop)
        );
    }

    void update() {
        if (target == 0) return;

        double error = target - flywheel.flywheel.getVelocity();
        double power = target / 2800.0 + 0.0008 * error;
        flywheel.flywheel.setPower(Math.max(0, Math.min(1, power)));
    }

    void stop() {
        target = 0;
        transfer.StopTransfer();
        flywheel.StopSpin();
    }
}
