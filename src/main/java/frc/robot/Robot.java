// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.spikes2212.dashboard.RootNamespace;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.swerve.Drivetrain;
import frc.robot.vision.Vision;

public class Robot extends TimedRobot {

    private final Drivetrain swerve;
    private final Vision vision;
    private final AutonomousContainer container;
    private final OI oi;


    public Robot() {
        swerve = Drivetrain.getInstance();
        vision = Vision.getInstance();
        container = new AutonomousContainer(swerve);

        DataLogManager.start();
        DataLogManager.logNetworkTables(false);
        oi = new OI();
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        container.updateNamespace();
    }

    @Override
    public void disabledInit() {
        CommandScheduler.getInstance().cancelAll();
        vision.setThrottle(true);
        swerve.setBrakeMode(false);
    }

    @Override
    public void disabledExit() {
        vision.setThrottle(false);
        swerve.setBrakeMode(true);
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