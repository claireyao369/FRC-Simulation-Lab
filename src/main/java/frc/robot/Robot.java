// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.simulation.RobotConfig;
import frc.robot.simulation.SwerveDriveSim;
import frc.robot.simulation.FieldVisualization;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.simulation.DriverInput;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  // Simulation components
  private SwerveDriveSim driveSim;
  private FieldVisualization fieldVis;
  // Simulation test timer
  private double simTime = 0.0;
  private boolean testStarted = false;
  // Driver Input
  private DriverInput driverInput;


  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.
    m_robotContainer = new RobotContainer();
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}


  @Override
  public void simulationInit() {

    driveSim = new SwerveDriveSim();
    fieldVis = new FieldVisualization();
    driverInput = new DriverInput();

    fieldVis.update(driveSim.getPose());
  }

  @Override
  public void simulationPeriodic() {

    
    // Interactive driver control
    if (isTeleopEnabled()) {

        testStarted = false;

        ChassisSpeeds speeds = driverInput.getSpeeds(
            driveSim.getPose().getRotation()
        );

        driveSim.drive(
            speeds.vxMetersPerSecond,
            speeds.vyMetersPerSecond,
            speeds.omegaRadiansPerSecond
        );

        driveSim.update();
        fieldVis.update(driveSim.getPose());

        return;
    }

    // Stop movement when the robot is disabled
    if (!isAutonomousEnabled()) {

      driveSim.drive(0, 0, 0);
      testStarted = false;
      fieldVis.update(driveSim.getPose());
      return;
    }

    // Reset at the beginning of each test
    if (!testStarted) {

      simTime = 0.0;

      driveSim.resetPose(
          new Pose2d(2.0, 2.0, new Rotation2d())
      );

      testStarted = true;
    }

    // Predetermined movement sequence
    if (simTime < 2.0) {

      // Drive forward
      driveSim.drive(1.0, 0, 0);

    } else if (simTime < 4.0) {

      // Strafe left
      driveSim.drive(0, 1.0, 0);

    } else if (simTime < 6.0) {

      // Rotate counterclockwise
      driveSim.drive(0, 0, Math.PI / 4);

    } else if (simTime < 8.0) {

      // Drive forward while rotating
      driveSim.drive(1.0, 0, Math.PI / 4);

    } else {

      // Stop
      driveSim.drive(0, 0, 0);
    }

    // Update the virtual robot
    driveSim.update();

    // Update field visualization
    fieldVis.update(driveSim.getPose());

    // Advance simulation time
    simTime += RobotConfig.TIME_STEP;
  }



}
