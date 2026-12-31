package org.firstinspires.ftc.teamcode.TestAutosONLY;

import static com.pedropathing.api.Paths.*;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.HOOD_INITIAL_OFFSET;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Auto.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsytems.PollenFlywheel;
import org.firstinspires.ftc.teamcode.subsytems.PollenTurret;
import org.firstinspires.ftc.teamcode.subsytems.Transfer;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

// BLUE: wait for partner to tip the hive, shoot 4, flower, shoot 4, side flower, shoot those into the lower hive
@Autonomous(name = "TopBlueLowerHive")
public class TopBlueLowerHive extends OpMode {

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private PollenFlywheel pollenFlywheel;
    private PollenTurret pollenTurret;
    private Servo pollenHood;

    // Timing (milliseconds)
    private static final double PARTNER_DELAY = 5000; // wait for partner to shoot and tip the hive
    private static final double SPIN_UP = 1500;       // time for flywheel to speed up and turret to turn
    private static final double FEED = 1000;          // time for all balls to get pushed into flywheel to shoot
    private static final double INTAKE = 1000;        // time for waiting by flower for intake

    // Shooter numbers: TUNE THESE ON THE ROBOT
    // Turret is in degrees: 0 = front of the robot, 180 = back
    // Speed is in flywheel ticks per second
    private static final double TURRET_SHOT_1 = 174.9; //degrees
    private static final double SPEED_SHOT_1 = 1303; //flywheel ticks per second
    private static final double TURRET_SHOT_2 = 187.5;
    private static final double SPEED_SHOT_2 = 1272;
    private static final double TURRET_SHOT_3 = 262.2;
    private static final double SPEED_SHOT_3 = 1202;
    private static final double FLYWHEEL_KF = 1.0 / 2800; // 1 / top speed of the flywheel motor
    private static final double FLYWHEEL_KP = 0.0008;

    private double flywheelTarget = 0;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(79.913, 9.005, 270); // touching the wall, first shot is from here
    private final Pose flowerControl = p.of(79.98, 17.5, 270);
    private final Pose flower = p.of(94.92, 13.89, 270);
    private final Pose shootPose = p.of(89.3, 14.5, 270); // second shot
    private final Pose sideControl1 = p.of(131.5, 19.5, 0);
    private final Pose sideControl2 = p.of(113.5, 94.5, 0);
    private final Pose sideFlower = p.of(127.6, 94.5, 0);
    private final Pose lowerControl1 = p.of(117.5, 94.5, 0);
    private final Pose lowerControl2 = p.of(115.5, 117.5, 0);
    private final Pose lowerShootPose = p.of(87.5, 109.5, 0); // shoot into the lower hive from here

    // Paths
    private Path startToFlower() {
        return curve(startPose, flowerControl, flower).linear(startPose, flower);
    }
    private Path flowerToShoot() {
        return line(flower, shootPose).linear(flower, shootPose);
    }
    private Path shootToSideFlower() {
        return curve(shootPose, sideControl1, sideControl2, sideFlower).linear(shootPose, sideFlower);
    }
    private Path sideFlowerToLowerShoot() {
        return curve(sideFlower, lowerControl1, lowerControl2, lowerShootPose).linear(sideFlower, lowerShootPose);
    }

    // Aim and spin up, feed the balls, then stop
    private Command shoot(double turretAngle, double speed) {
        return sequential(
                instant(() -> {
                    pollenTurret.targetPosition(turretAngle);
                    pollenHood.setPosition(HOOD_INITIAL_OFFSET);
                    flywheelTarget = speed;
                }),
                waitMs(SPIN_UP),
                transfer.spin(),
                waitMs(FEED),
                transfer.stopTransfer(),
                instant(() -> flywheelTarget = 0)
        );
    }

    private Command autoRoutine() {
        return sequential(
                // 1. Wait for our partner to tip the hive
                waitMs(PARTNER_DELAY),

                // 2. Shoot the 4 preloads
                shoot(TURRET_SHOT_1, SPEED_SHOT_1),

                // 3. Intake from the flower
                intake.intakeBall(),
                follow(follower, startToFlower()),
                waitMs(INTAKE),
                intake.intakeBallStop(),

                // 4. Shoot those into the hive
                follow(follower, flowerToShoot()),
                shoot(TURRET_SHOT_2, SPEED_SHOT_2),

                // 5. Intake from the side flower
                intake.intakeBall(),
                follow(follower, shootToSideFlower()),
                waitMs(INTAKE),
                intake.intakeBallStop(),

                // 6. Drive below the hive and shoot into the lower hive
                follow(follower, sideFlowerToLowerShoot()),
                shoot(TURRET_SHOT_3, SPEED_SHOT_3)
        );
    }

    // Keeps the flywheel at its target speed, runs every loop
    private void updateFlywheel() {
        double velocity = pollenFlywheel.flywheel.getVelocity();
        double power = 0;
        if (flywheelTarget > 0) {
            power = FLYWHEEL_KF * flywheelTarget + FLYWHEEL_KP * (flywheelTarget - velocity);
        }
        pollenFlywheel.flywheel.setPower(Math.max(0, Math.min(1, power)));
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        pollenFlywheel = new PollenFlywheel(hardwareMap);
        pollenTurret = new PollenTurret(hardwareMap);
        pollenHood = hardwareMap.get(Servo.class, "Pollen Hood");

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
        updateFlywheel();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Flywheel Target", flywheelTarget);
        telemetry.addData("Flywheel Speed", pollenFlywheel.flywheel.getVelocity());
        telemetry.update();
    }
}
