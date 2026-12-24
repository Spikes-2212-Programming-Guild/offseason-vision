package frc.robot.swerve;// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.vision.Vision;
import swervelib.*;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

import java.io.File;
import java.util.Arrays;
import java.util.function.DoubleSupplier;

// TODO - make the code reset all motor settings on startup
public class Drivetrain extends SubsystemBase {

    private final SwerveDrive swerveDrive;
    private final Vision vision;

    private static Drivetrain instance;

    public static Drivetrain getInstance() {
        if (instance == null) {
            instance = new Drivetrain(new File(Filesystem.getDeployDirectory(), "swerve"),
                    Vision.getInstance());
        }
        return instance;
    }

    private Drivetrain(File directory, Vision vision) {
        this.vision = vision;
        Pose2d startingPose = Pose2d.kZero;
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
        try {
            swerveDrive = new SwerveParser(directory).createSwerveDrive(SwerveConstants.MAX_SPEED, startingPose);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
        swerveDrive.setGyroOffset(new Rotation3d(Units.Degree.of(0),
                Units.Degree.of(0), Units.Degree.of(180)));
        swerveDrive.setHeadingCorrection(false);
        swerveDrive.setCosineCompensator(true);
        swerveDrive.setAngularVelocityCompensation(false, false, 0.1);
        swerveDrive.setModuleEncoderAutoSynchronize(false,
                1); // Enable if you want to resynchronize your absolute encoders and motor encoders periodically when they are not moving.
//        setupHighRateOdometry();
        setupVoltageCompensation();
        // TODO - add a method to reset all motors and sensors on startup
        // TODO - tune the angle pidf
    }

    private void setupVoltageCompensation() {
        for (SwerveModule module : swerveDrive.getModules()) {
            module.getDriveMotor().setVoltageCompensation(12);
            module.getAngleMotor().setVoltageCompensation(12);
        }
    }

    private void setupHighRateOdometry() {
        swerveDrive.setOdometryPeriod(0.01); // 100Hz
        swerveDrive.updateCacheValidityPeriods(10, 10, 10);
    }

    public Command centerModulesCommand() {
        return run(() -> Arrays.asList(swerveDrive.getModules()).forEach(it -> it.setAngle(0.0)));
    }

    public Command driveForward() {
        return run(() -> {
            swerveDrive.drive(new Translation2d(1, 0), 0, false, false);
        }).finallyDo(() ->
                swerveDrive.drive(new Translation2d(0, 0), 0, false, false)
        );
    }

    public Command angleSysIdCmd() {
        var routine = SwerveDriveTest.setAngleSysIdRoutine(new SysIdRoutine.Config(), this, swerveDrive);
        return SwerveDriveTest.generateSysIdCommand(routine, 3, 5, 3);
    }

    public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX) {
        return run(() -> {
            swerveDrive.drive(SwerveMath.scaleTranslation(new Translation2d(
                            translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
                            translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()), 0.8),
                    Math.pow(angularRotationX.getAsDouble(), 3) * swerveDrive.getMaximumChassisAngularVelocity(),
                    true,
                    false);
        });
    }

    public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
        swerveDrive.drive(translation, rotation, fieldRelative, false);
    }

    public void driveFieldOriented(ChassisSpeeds velocity) {
        swerveDrive.driveFieldOriented(velocity);
    }

    public Command driveFieldOriented(SwerveInputStream input) {
        return run(() -> swerveDrive.driveFieldOriented(input.get()));
    }

    public void drive(ChassisSpeeds velocity) {
        swerveDrive.drive(velocity);
    }

    public void resetOdometry(Pose2d initialHolonomicPose) {
        swerveDrive.resetOdometry(initialHolonomicPose);
    }

    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    public InstantCommand zeroGyro() {
        return new InstantCommand(swerveDrive::zeroGyro);
    }

    public static boolean shouldFlipPath() {
        var alliance = DriverStation.getAlliance();
        return alliance.filter(value -> value == DriverStation.Alliance.Red).isPresent();
    }

    public void setBrakeMode(boolean brake) {
        for (SwerveModule swerveModule : swerveDrive.getModules()) {
            swerveModule.getAngleMotor().setMotorBrake(brake);
            swerveModule.getDriveMotor().setMotorBrake(brake);
        }
    }

    public Rotation2d getOdometryHeading() {
        return swerveDrive.getOdometryHeading();
    }

    public AngularVelocity getYawRate() {
        return Units.RadiansPerSecond.of(swerveDrive.getRobotVelocity().omegaRadiansPerSecond);
    }

    public ChassisSpeeds getFieldVelocity() {
        return swerveDrive.getFieldVelocity();
    }

    public ChassisSpeeds getRobotVelocity() {
        return swerveDrive.getRobotVelocity();
    }

    public SwerveController getSwerveController() {
        return swerveDrive.swerveController;
    }

    public SwerveDriveConfiguration getSwerveDriveConfiguration() {
        return swerveDrive.swerveDriveConfiguration;
    }

    public void lock() {
        swerveDrive.lockPose();
    }

    public SwerveDrive getSwerveDrive() {
        return swerveDrive;
    }

    private void updateVision() {
        vision.setRobotYaw(getOdometryHeading(), getYawRate());
        vision.getVisionMeasurement().ifPresent(m -> swerveDrive.addVisionMeasurement(
                m.poseEstimate().pose.toPose2d(), m.poseEstimate().timestampSeconds, m.standardDeviations().toMatrix()
        ));
    }

    @Override
    public void periodic() {
        super.periodic();
        swerveDrive.updateOdometry();
        updateVision();
    }
}