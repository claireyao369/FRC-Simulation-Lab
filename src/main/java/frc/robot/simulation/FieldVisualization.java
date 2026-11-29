
package frc.robot.simulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class FieldVisualization {
    private final Field2d field = new Field2d();
    public FieldVisualization() {
        SmartDashboard.putData("Simulation Field", field);
    }

    public void update(Pose2d pose) {
        field.setRobotPose(pose);
        SmartDashboard.putNumber(
            "Robot X (m)", pose.getX()
        );

        SmartDashboard.putNumber(
            "Robot Y (m)", pose.getY()
        );

        SmartDashboard.putNumber(
            "Robot Heading (deg)",
            pose.getRotation().getDegrees()
        );
    }
}