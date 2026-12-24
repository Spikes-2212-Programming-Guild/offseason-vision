package frc.robot;


import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;
import frc.robot.swerve.Drivetrain;
import swervelib.SwerveInputStream;

import java.util.function.Supplier;

public class OI {

    private final CommandPS4Controller driverPS = new CommandPS4Controller(0);
    private final Drivetrain swerve = Drivetrain.getInstance();
    private final Supplier<Double> voltageMultiplier =
            OI::limitDriveVelocity;

    public static double limitDriveVelocity() {
        double batteryVoltage = RobotController.getBatteryVoltage();
        double maxVoltage = 12.0;
        double minVoltage = 7.0;
        double scale = MathUtil.clamp(
                (batteryVoltage - minVoltage) / (maxVoltage - minVoltage),
                0.0,
                1.0
        );

        return MathUtil.clamp(scale, -1.0, 1.0);
    }

    private final SwerveInputStream driveStream = new SwerveInputStream(swerve.getSwerveDrive(),
            () -> -driverPS.getLeftY() * voltageMultiplier.get(),
            () -> -driverPS.getLeftX() * voltageMultiplier.get(),
            () -> driverPS.getRightX() * voltageMultiplier.get())
            .withControllerRotationAxis(() -> driverPS.getRightX() * voltageMultiplier.get())
            .deadband(0.1)
            .allianceRelativeControl(true);

    public OI() {
        swerve.setDefaultCommand(swerve.driveFieldOriented(driveStream));
        driverPS.circle().onTrue(swerve.zeroGyro());
        driverPS.cross().onTrue(new InstantCommand(
                () -> swerve.resetOdometry(Pose2d.kZero)
        ));
        driverPS.square().onTrue(swerve.driveCommand(() -> 0.1, () -> 0, () -> 0).withTimeout(1));
        driverPS.triangle().whileTrue(swerve.angleSysIdCmd());
    }
}