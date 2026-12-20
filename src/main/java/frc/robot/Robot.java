// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.swerve.SwerveSubsystem;
import frc.robot.vision.Vision;
import swervelib.SwerveInputStream;

public class Robot extends TimedRobot {

    private final SwerveSubsystem swerve;
    private final Vision vision;

    public Robot() {
        swerve = SwerveSubsystem.getInstance();
        vision = Vision.getInstance();
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        SwerveSubsystem.getInstance().updateVision();
    }

    @Override
    public void disabledInit() {
        CommandScheduler.getInstance().cancelAll();
        vision.setThrottle(true);
        SwerveSubsystem.getInstance().setIdleMode(false);
    }

    @Override
    public void disabledExit() {
        vision.setThrottle(false);
        SwerveSubsystem.getInstance().setIdleMode(true);
    }

    @Override
    public void disabledPeriodic() {

    }

    @Override
    public void autonomousInit() {

    }

    @Override
    public void autonomousPeriodic() {

    }

    @Override
    public void teleopInit() {
        OI oi = new OI();
        SwerveInputStream driveAngularVelocity = SwerveInputStream.of(
                        swerve.getSwerveDrive(),
                        oi::getLeftY,
                        oi::getLeftX
                )
                .withControllerRotationAxis(oi::getRightX)
                .deadband(0.1)
                .scaleTranslation(0.8)
                .scaleRotation(0.8);
        swerve.setDefaultCommand(swerve.driveFieldOriented(driveAngularVelocity));
    }

    @Override
    public void teleopPeriodic() {
    }

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {

    }

    @Override
    public void simulationInit() {

    }

    @Override
    public void simulationPeriodic() {

    }
}