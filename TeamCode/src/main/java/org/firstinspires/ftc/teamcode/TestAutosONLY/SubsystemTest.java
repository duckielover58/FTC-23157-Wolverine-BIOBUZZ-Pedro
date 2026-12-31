package org.firstinspires.ftc.teamcode.TestAutosONLY;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.UltrasonicSensor;
import com.qualcomm.robotcore.util.Range;

import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.HOOD_INITIAL_OFFSET;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.HOOD_TICKS_PER_DEGREE;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.TURRET_TICKS_PER_DEGREE;

@TeleOp(name = "Subsystem Test", group = "Test")
public class SubsystemTest extends OpMode {
    private enum Device {
        POLLEN_FLYWHEEL("Pollen Flywheel"), NECTAR_FLYWHEEL("Nectar Flywheel"),
        INTAKE("Intake"), TRANSFER("Transfer"),
        POLLEN_HOOD("Pollen Hood"), NECTAR_HOOD("Nectar Hood"),
        POLLEN_TURRET("pollenTurret"), NECTAR_TURRET("nectarTurret");

        final String name;

        Device(String name) {
            this.name = name;
        }
    }

    private final Device[] devices = Device.values();
    private int index;
    private DcMotorEx motor;
    private Servo servo;
    private UltrasonicSensor pollenMag, nectarMag;
    private double power, stagedAngle;
    private boolean armed;

    @Override
    public void init() {
        pollenMag = hardwareMap.tryGet(UltrasonicSensor.class, "Pollen Mag");
        nectarMag = hardwareMap.tryGet(UltrasonicSensor.class, "Nectar Mag");
        select(0);
    }

    private void select(int next) {
        if (motor != null) motor.setPower(0);
        index = (next + devices.length) % devices.length;
        Device device = devices[index];
        motor = null;
        servo = null;
        armed = false;
        power = 0.20;
        stagedAngle = Double.NaN;

        switch (device) {
            case POLLEN_HOOD:
            case NECTAR_HOOD:
            case POLLEN_TURRET:
            case NECTAR_TURRET:
                servo = hardwareMap.tryGet(Servo.class, device.name);
                break;
            default:
                motor = hardwareMap.tryGet(DcMotorEx.class, device.name);
                if (motor != null) motor.setPower(0);
        }
    }

    @Override
    public void loop() {
        if (gamepad1.leftBumperWasPressed()) select(index - 1);
        if (gamepad1.rightBumperWasPressed()) select(index + 1);

        // Require release after switching devices or pressing stop.
        if (gamepad1.b) armed = false;
        else if (!gamepad1.a && !gamepad1.x) armed = true;

        int step = (gamepad1.dpadUpWasPressed() ? 1 : 0)
                - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        if (gamepad1.b) step = 0;

        telemetry.addData("LB / RB select", devices[index].name);
        if (motor != null) testMotor(step);
        else if (servo != null) testServo(step);
        else telemetry.addLine("Device missing or wrong type in robot configuration");

        showMagazine("Pollen Mag", pollenMag);
        showMagazine("Nectar Mag", nectarMag);
        telemetry.update();
    }

    private void testMotor(int step) {
        Device device = devices[index];
        boolean reversible = device == Device.INTAKE || device == Device.TRANSFER;
        power = Range.clip(power + step * 0.05, 0, 1);
        double output = 0;
        if (armed && gamepad1.a && !gamepad1.x) output = power;
        if (armed && reversible && gamepad1.x && !gamepad1.a) output = -power;
        // Match Intake.in(), which uses negative motor power.
        if (device == Device.INTAKE) output = -output;
        motor.setPower(output);

        telemetry.addLine(reversible ? "Hold A forward / X reverse / B stop" : "Hold A to spin / B stop");
        telemetry.addData("D-pad up/down power", "%.2f", power);
        telemetry.addData("Applied power", "%.2f", motor.getPower());
        telemetry.addData("Velocity (ticks/s)", "%.0f", motor.getVelocity());
    }

    private void testServo(int step) {
        boolean hood = devices[index] == Device.POLLEN_HOOD || devices[index] == Device.NECTAR_HOOD;
        double offset = hood ? HOOD_INITIAL_OFFSET : 0;
        double scale = hood ? HOOD_TICKS_PER_DEGREE : TURRET_TICKS_PER_DEGREE;
        double maxAngle = hood ? 90 : 360;
        double position = servo.getPosition();
        double angle = (position - offset) / scale;
        if (gamepad1.b || Double.isNaN(stagedAngle)) {
            stagedAngle = Double.isNaN(angle) ? (hood ? 0 : 180) : Range.clip(angle, 0, maxAngle);
        }

        // Stage adjustments without moving the linkage until A is pressed.
        stagedAngle = Range.clip(stagedAngle + step * 5, 0, maxAngle);
        if (armed && gamepad1.a && !gamepad1.x && !Double.isNaN(stagedAngle)) {
            position = offset + stagedAngle * scale;
            servo.setPosition(position);
            armed = false;
        }
        telemetry.addLine("D-pad up/down: stage 5 deg | A: apply | B: cancel");
        telemetry.addData("Target (deg)", "%.1f", stagedAngle);
        telemetry.addData("Last commanded position", "%.3f", position);
    }

    private void showMagazine(String name, UltrasonicSensor sensor) {
        if (sensor == null) {
            telemetry.addData(name, "Missing");
            return;
        }
        double level = sensor.getUltrasonicLevel();
        String state = Double.isNaN(level) || level < 0 ? "Invalid" : level < 15 ? "Loaded" : "Empty";
        telemetry.addData(name, "%.1f  %s", level, state);
    }

    @Override
    public void stop() {
        if (motor != null) motor.setPower(0);
    }
}
