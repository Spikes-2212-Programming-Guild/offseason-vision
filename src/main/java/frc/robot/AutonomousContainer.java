package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.spikes2212.control.PIDSettings;
import com.spikes2212.dashboard.RootNamespace;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.swerve.Drivetrain;
import org.json.simple.parser.ParseException;

import java.io.IOException;

public class AutonomousContainer {

    private static final RootNamespace namespace = new RootNamespace("autonomous");

    private final Drivetrain drivetrain;

    private static final double FF_SCALER = 1;

    private Pose2d pathplannerTargetPose;

    private final PIDController xPidController;
    private final PIDController yPidController;
    private final ProfiledPIDController rotationalPidController;

    private static final PIDSettings X_CONTROLLER_SETTINGS =
            namespace.addPIDNamespace("x controller settings", PIDSettings.EMPTY_PID_SETTINGS);
    private static final PIDSettings Y_CONTROLLER_SETTINGS =
            namespace.addPIDNamespace("y controller settings", PIDSettings.EMPTY_PID_SETTINGS);
    private static final PIDSettings ROTATIONAL_CONTROLLER_SETTINGS =
            namespace.addPIDNamespace("rotational controller settings", PIDSettings.EMPTY_PID_SETTINGS);

    public AutonomousContainer(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;

        configureAutoBuilder();
        setupTargetPoseUpdateLoop();
        configureDashboard();

        xPidController = buildPIDControllerFromSettings(X_CONTROLLER_SETTINGS);
        yPidController = buildPIDControllerFromSettings(Y_CONTROLLER_SETTINGS);
        rotationalPidController = buildProfiledPIDControllerFromSettings(ROTATIONAL_CONTROLLER_SETTINGS);
    }

    private void configureAutoBuilder() {
        AutoBuilder.configure(
                drivetrain::getPose,
                drivetrain::resetOdometry,
                drivetrain::getRobotVelocity,
                this::driveByCorrectedSpeed,
                new PPHolonomicDriveController(
                        new PIDConstants(0, 0, 0),
                        new PIDConstants(0, 0, 0)),
                getRobotConfig(),
                Drivetrain::shouldFlipPath
        );
    }

    private ChassisSpeeds getPIDChassisSpeedsToPose(Pose2d targetPose) {
        Pose2d currentPose = drivetrain.getPose();
        double xSpeed = xPidController.calculate(currentPose.getX(), targetPose.getX());
        double ySpeed = yPidController.calculate(currentPose.getY(), targetPose.getY());
        double rotationalSpeed = rotationalPidController.calculate(drivetrain.getOdometryHeading().getRadians(),
                targetPose.getRotation().getRadians());

        xSpeed = xPidController.atSetpoint() ? 0 : xSpeed;
        ySpeed = yPidController.atSetpoint() ? 0 : ySpeed;
        rotationalSpeed = rotationalPidController.atSetpoint() ? 0 : rotationalSpeed;

        return new ChassisSpeeds(xSpeed, ySpeed, rotationalSpeed);
    }

    private ChassisSpeeds getScaledFFSpeeds(ChassisSpeeds feedForwardSpeeds) {
        return feedForwardSpeeds.times(FF_SCALER);
    }

    private void driveByCorrectedSpeed(ChassisSpeeds feedForwardSpeeds) {
        ChassisSpeeds calculatePID = getPIDChassisSpeedsToPose(pathplannerTargetPose);
        ChassisSpeeds scaledFeedForward = getScaledFFSpeeds(feedForwardSpeeds);
        ChassisSpeeds output = calculatePID.plus(scaledFeedForward);
        drivetrain.drive(new ChassisSpeeds(
                        output.vxMetersPerSecond,
                        output.vyMetersPerSecond,
                        output.omegaRadiansPerSecond
                )
        );
    }

    private static PIDController buildPIDControllerFromSettings(PIDSettings settings) {
        return new PIDController(settings.getkP(), settings.getkI(), settings.getkD());
    }

    private static ProfiledPIDController buildProfiledPIDControllerFromSettings(PIDSettings settings) {
        return new ProfiledPIDController(settings.getkP(), settings.getkI(), settings.getkD(),
                new TrapezoidProfile.Constraints(2, 4));
    }

    private static RobotConfig getRobotConfig() {
        try {
            return RobotConfig.fromGUISettings();
        } catch (IOException | ParseException e) {
            throw new RuntimeException("path planner config missing");
        }
    }

    public void configureDashboard() {
        namespace.publishBoolean("should mirror", Drivetrain::shouldFlipPath);
        namespace.publishCommand("auto", new PathPlannerAuto("New Auto"));
    }

    public void updateNamespace(){
        namespace.update();
    }

    private void setupTargetPoseUpdateLoop() {
        PathPlannerLogging.setLogTargetPoseCallback((pose) -> pathplannerTargetPose = pose);
    }
}
