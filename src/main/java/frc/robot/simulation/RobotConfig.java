package frc.robot.simulation;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

public class RobotConfig {
    // Physical Dimensions (unit = m)
    public static final double ROBOT_LENGTH = 0.68;
    public static final double ROBOT_WIDTH = 0.68;
    public static final double ROBOT_HEIGHT = 0.52;

    public static final double WHEEL_DIAMETER = 0.095;
    public static final double WHEEL_RADIUS = WHEEL_DIAMETER / 2.0;

    public static final double WHEELBASE = 3.0;
    public static final double TRACK_WIDTH = 0.51;

    // Temporary simulation speed limits
    public static final double MAX_LINEAR_SPEED = 3.0;
    public static final double MAX_ANGULAR_SPEED = Math.toRadians(270);

    // Simulation time step (seconds)
    public static final double TIME_STEP =0.02;

    // Swerve module positions relative to robot center
    public static final Translation2d FRONT_LEFT = new Translation2d(WHEELBASE / 2, TRACK_WIDTH / 2);
    public static final Translation2d FRONT_RIGHT = new Translation2d(WHEELBASE / 2, -TRACK_WIDTH / 2);
    public static final Translation2d BACK_LEFT = new Translation2d(-WHEELBASE / 2, TRACK_WIDTH / 2);
    public static final Translation2d BACK_RIGHT = new Translation2d(-WHEELBASE / 2, -TRACK_WIDTH / 2);

    // Swerve drivetrain math model
    public static final SwerveDriveKinematics KINEMATICS = new SwerveDriveKinematics(
        FRONT_LEFT,
        FRONT_RIGHT,
        BACK_LEFT,
        BACK_RIGHT
    );
}
