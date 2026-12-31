package org.firstinspires.ftc.teamcode.subsytems;

public class globalConstants {
    public static final double BLUE_1_X = 84.0;
    public static final double BLUE_1_Y = 55.0;
    public static final double BLUE_2_X = 84.0;
    public static final double BLUE_2_Y = 84.0;
    public static final double RED_1_X = 57.0;
    public static final double RED_1_Y = 57.0;
    public static final double RED_2_X = 57.0;
    public static final double RED_2_Y = 88.0;

    public static final double VERT_TARGET = 1.5;
    public static final double LAUNCH_HEIGHT = 0.393;
    public static final double TIME = 0.48;

    // Flywheel constants
    public static final double FLYWHEEL_KP = 0.0008;
    public static final double FLYWHEEL_KF = 1.0 / 2800; // Same ticks/s at full power as the top autos
    public static final double FLYWHEEL_DEFAULT_TARGET = 740.0;
    public static final double WHEEL_DIAMETER_METERS = 0.072;
    public static final double TICKS_PER_REV = 28.0;

    // Hood constants
    public static final double HOOD_TICKS_PER_DEGREE = 1.0 / 360.0;
    public static final double HOOD_INITIAL_OFFSET = 0.4;

    // Turret constants
    public static final double TURRET_TICKS = 415.0;
    public static final double TURRET_DEGREES_PER_TICK = 360.0;
    public static final double TURRET_TICKS_PER_DEGREE = 1.0 / TURRET_DEGREES_PER_TICK;
}
