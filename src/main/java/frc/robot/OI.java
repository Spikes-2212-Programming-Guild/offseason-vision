package frc.robot;


import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;
import frc.robot.swerve.Drivetrain;
import swervelib.SwerveInputStream;

public class OI {

    private final CommandPS4Controller driverPS = new CommandPS4Controller(0);
    private final Drivetrain swerve = Drivetrain.getInstance();

    private final SwerveInputStream driveStream = new SwerveInputStream(swerve.getSwerveDrive(),
            () -> -driverPS.getLeftY(), () -> -driverPS.getLeftX(), () -> -driverPS.getRightX())
            .withControllerRotationAxis(() -> -driverPS.getRightX())
            .deadband(0.1)
            .allianceRelativeControl(true);

    public OI() {
        swerve.setDefaultCommand(swerve.driveFieldOriented(driveStream));
        driverPS.circle().onTrue(swerve.zeroGyro());
        driverPS.cross().onTrue(new InstantCommand(
                () -> swerve.resetOdometry(Pose2d.kZero)
        ));
        driverPS.square().onTrue(swerve.driveCommand(() ->0.1, () -> 0, () ->0).withTimeout(1));
        driverPS.triangle().whileTrue(swerve.angleSysIdCmd());
    }
}