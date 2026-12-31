package org.firstinspires.ftc.teamcode.TestAutosONLY;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.Auto.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsytems.PollenFlywheel;
import org.firstinspires.ftc.teamcode.subsytems.PollenHood;
import org.firstinspires.ftc.teamcode.subsytems.PollenMag;
import org.firstinspires.ftc.teamcode.subsytems.PollenTurret;
import org.firstinspires.ftc.teamcode.subsytems.Transfer;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.ivy.Command;

@Autonomous(name = "testHiveUpRed")
public class testHiveUpRed extends OpMode{

    private Follower follower;
    private Intake intake;
    private PollenFlywheel pollenFlywheel;
    private PollenHood pollenHood;
    private PollenTurret pollenTurret;
    private Transfer transfer;
    private PollenMag pollenMag;
    private boolean shooting;

    //Poses
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(61.58712417140151,132.49497514204546,90);
    private final Pose cp1 = p.of(61.52,124, 90);
    private final Pose end1 = p.of(46.58,127.61,90);
    private final Pose park = p.of(14.97,123.39,90);

    private Path startToFlower() {
        return curve(startPose, cp1, end1).linear(startPose, end1);
    }
    private Path flowerToPark() { return line(end1, park).linear(end1, park); }

    private Command shootingSequence() {
        return sequential(
                instant(() -> {
                    Pose pose = follower.pose();
                    pollenTurret.TrackRed(pose.x(), pose.y(), pose.heading());
                    pollenHood.AdjustHoodRed(pose.x(), pose.y(), pollenFlywheel.flywheel.getVelocity());
                    shooting = pollenMag.isLoaded();
                }),
                waitMs(1500),
                instant(() -> {
                    if (shooting) transfer.Spin();
                }),
                waitMs(1000),
                instant(this::stopShooting)
        );
    }

    private void stopShooting() {
        shooting = false;
        transfer.StopTransfer();
        pollenFlywheel.StopSpin();
    }

    private Command autoRoutine() {
        return sequential(
                shootingSequence(),
                follow(follower, startToFlower()),
                intake.intakeBall(),
                waitMs(1000),
                intake.intakeBallStop(),
                follow(follower, flowerToPark())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        
        intake = new Intake(hardwareMap);
        pollenFlywheel = new PollenFlywheel(hardwareMap);
        pollenHood = new PollenHood(hardwareMap);
        pollenTurret = new PollenTurret(hardwareMap);
        transfer = new Transfer(hardwareMap);
        pollenMag = new PollenMag(hardwareMap);

        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        if (shooting) {
            if (!pollenMag.isLoaded()) {
                stopShooting();
            } else {
                Pose pose = follower.pose();
                pollenFlywheel.adjustTargetSpeedRed(pose.x(), pose.y());
                pollenFlywheel.Spin();
            }
        }

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        stopShooting();
        intake.stop();
    }
}
