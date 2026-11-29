
package frc.robot.simulation;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

public class DriverInput {

    private final Joystick controller = new Joystick(0);

    private static final double DEADBAND = 0.10;

    public ChassisSpeeds getSpeeds(Rotation2d heading) {

        // Prevent input errors when no controller is assigned
        if (DriverStation.getStickAxisCount(0) < 3) {
            return new ChassisSpeeds();
        }

        // Read joystick axes
        double forward = -controller.getRawAxis(1);
        double sideways = -controller.getRawAxis(0);
        double rotation = -controller.getRawAxis(2);

        // Remove small unwanted inputs
        forward = MathUtil.applyDeadband(forward, DEADBAND);
        sideways = MathUtil.applyDeadband(sideways, DEADBAND);
        rotation = MathUtil.applyDeadband(rotation, DEADBAND);

        // Convert inputs into physical velocities
        double vx = forward * RobotConfig.MAX_LINEAR_SPEED;
        double vy = sideways * RobotConfig.MAX_LINEAR_SPEED;
        double omega = rotation * RobotConfig.MAX_ANGULAR_SPEED;

        // Convert field-relative input into robot-relative motion
        return ChassisSpeeds.fromFieldRelativeSpeeds(
            vx, vy, omega, heading
        );
    }
}



