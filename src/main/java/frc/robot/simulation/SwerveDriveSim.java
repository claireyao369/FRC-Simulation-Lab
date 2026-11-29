
package frc.robot.simulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

public class SwerveDriveSim {
    // Initial robot position on the field
    private Pose2d robotPose =
        new Pose2d(2.0, 2.0, new Rotation2d());

    // Requested robot velocity
    private ChassisSpeeds commandedSpeeds =
        new ChassisSpeeds();

    // Individual swerve module states
    private SwerveModuleState[] moduleStates =
        RobotConfig.KINEMATICS.toSwerveModuleStates(
            commandedSpeeds
        );

    // Set desired robot movement
    public void drive(double vx, double vy, double omega) {
        commandedSpeeds = new ChassisSpeeds(vx, vy, omega);
        moduleStates =
            RobotConfig.KINEMATICS.toSwerveModuleStates(
                commandedSpeeds
            );

        SwerveDriveKinematics.desaturateWheelSpeeds(
            moduleStates,
            RobotConfig.MAX_LINEAR_SPEED
        );
    }

    // Update  robot position
    public void update() {
        ChassisSpeeds actualSpeeds =
            RobotConfig.KINEMATICS.toChassisSpeeds(
                moduleStates
            );
        double dt = RobotConfig.TIME_STEP;

        robotPose = robotPose.exp(
            new Twist2d(
                actualSpeeds.vxMetersPerSecond * dt,
                actualSpeeds.vyMetersPerSecond * dt,
                actualSpeeds.omegaRadiansPerSecond * dt
            )
        );
    }

    // Return current robot position
    public Pose2d getPose() {
        return robotPose;
    }

    // Return individual wheel states
    public SwerveModuleState[] getModuleStates() {
        return moduleStates;
    }

    // Reset robot position
    public void resetPose(Pose2d newPose) {
        robotPose = newPose;
    }
}


