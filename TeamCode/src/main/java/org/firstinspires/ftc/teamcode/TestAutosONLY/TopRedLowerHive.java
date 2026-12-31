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

// RED: wait for partner to tip the hive, shoot 4, flower, shoot 4, side flower, shoot those into the lower hive
@Autonomous(name = "TopRedLowerHive")
public class TopRedLowerHive extends OpMode {

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private PollenFlywheel pollenFlywheel;
    private PollenTurret pollenTurret;
    private Servo pollenHood;

    // Timing (milliseconds)
    private static final double PARTNER_DELAY = 5000; // wait for partner to shoot and tip the hive
    private static final double SPIN_UP = 1500;       // flywheel speeds up and turret turns
    private static final double FEED = 1000;          // transfer pushes the balls into the flywheel
    private static final double INTAKE = 1000;        // sit at the flower and intake

    // Shooter numbers: TUNE THESE ON THE ROBOT
    // Turret is in degrees: 0 = front of the robot, 180 = back
    // Speed is in flywheel ticks per second
    private static final double TURRET_SHOT_1 = 174.1;
    private static final double SPEED_SHOT_1 = 1294;
    private static final double TURRET_SHOT_2 = 187.0;
    private static final double SPEED_SHOT_2 = 1263;
    private static final double TURRET_SHOT_3 = 263.2;
    private static final double SPEED_SHOT_3 = 1200;
    private static final double FLYWHEEL_KF = 1.0 / 2800; // 1 / top speed of the flywheel motor
    private static final double FLYWHEEL_KP = 0.0008;

    private double flywheelTarget = 0;

    // Poses (x, y, heading)
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(61.587, 132.495, 90); // touching the wall, first shot is from here
    private final Pose flowerControl = p.of(61.52, 124, 90);
    private final Pose flower = p.of(46.58, 127.61, 90);
    private final Pose shootPose = p.of(52.2, 127, 90); // second shot
    private final Pose sideControl1 = p.of(10, 122, 180);
    private final Pose sideControl2 = p.of(28, 47, 180);
    private final Pose sideFlower = p.of(13.9, 47, 180);
    private final Pose lowerControl1 = p.of(24, 47, 180);
    private final Pose lowerControl2 = p.of(26, 24, 180);
    private final Pose lowerShootPose = p.of(54, 32, 180); // shoot into the lower hive from here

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
