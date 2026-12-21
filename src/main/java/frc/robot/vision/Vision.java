package frc.robot.vision;

import com.spikes2212.dashboard.RootNamespace;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import limelight.Limelight;
import limelight.networktables.AngularVelocity3d;
import limelight.networktables.LimelightPoseEstimator;
import limelight.networktables.Orientation3d;
import limelight.networktables.PoseEstimate;
import limelight.results.RawFiducial;

import java.util.Optional;

import static edu.wpi.first.units.Units.DegreesPerSecond;

public class Vision extends SubsystemBase {

    private final RootNamespace namespace;
    private final Limelight limelight;
    private final LimelightPoseEstimator poseEstimator;

    private static Vision instance;

    public static Vision getInstance() {
        if (instance == null) {
            instance = new Vision();
        }
        return instance;
    }

    private Vision() {
        this.limelight = new Limelight(VisionConstants.LIMELIGHT_NAME);
        this.poseEstimator = limelight.createPoseEstimator(LimelightPoseEstimator.EstimationMode.MEGATAG2);
        this.namespace = new RootNamespace(VisionConstants.NAMESPACE_NAME);
        configureLimelight(limelight);
        configureDashboard();
    }

    private void configureLimelight(Limelight limelight) {
        limelight.getSettings()
                .withCameraOffset(VisionConstants.CAMERA_OFFSET)
                .save();
    }

    public void configureDashboard() {
        namespace.publishDouble("tag id", this::getCurrentTagId);
        namespace.publishDouble("temperature", this::getTemperature);
        namespace.publishBoolean("seeing target", this::seeingTarget);
    }

    public boolean seeingTarget() {
        return limelight.getData().targetData.getTargetStatus();
    }

    public double getHorizontalOffset() {
        return limelight.getData().targetData.getHorizontalOffset();
    }

    public double getVerticalOffset() {
        return limelight.getData().targetData.getVerticalOffset();
    }

    public double getTemperature() {
        double[] hw = limelight.getNTTable().getEntry("hw").getDoubleArray(new double[0]);
        return hw.length > 0 ? hw[0] : -1;
    }

    public double getCurrentTagId() {
        return limelight.getData().targetData.getAprilTagID();
    }

    public double getDistanceFromTag() {
        var data = limelight.getData();
        double targetId = getCurrentTagId();

        for (RawFiducial tag : data.getRawFiducials()) {
            if (tag.id == targetId) {
                return tag.distToCamera;
            }
        }
        return -1;
    }

    public double getAverageDistanceFromTag() {
        double[] botpose = limelight.getNTTable().getEntry("botpose").getDoubleArray(new double[0]);
        return botpose.length > 0 ? botpose[9] : -1;
    }

    public void setThrottle(boolean enable) {
        limelight.getSettings().withThrottle(enable ? VisionConstants.THROTTLE : 0).save();
    }

    public Optional<VisionMeasurement> getVisionMeasurement() {
        Optional<PoseEstimate> optional = poseEstimator.getPoseEstimate();
        if (optional.isEmpty()) return Optional.empty();

        PoseEstimate poseEstimate = optional.get();
        if (!isMeasurementAccurate(poseEstimate)) return Optional.empty();

        double standardDeviations =
                calculateStandardDeviation(2, poseEstimate.avgTagDist, poseEstimate.tagCount);

        return Optional.of(new VisionMeasurement(poseEstimate,
                new StandardDeviations(standardDeviations, standardDeviations, standardDeviations)));
    }

    public void setRobotYaw(Rotation2d rotation2d, AngularVelocity yawVelocity) {
        limelight.getSettings().withRobotOrientation(new Orientation3d(new Rotation3d(rotation2d),
                new AngularVelocity3d(DegreesPerSecond.zero(), DegreesPerSecond.zero(), yawVelocity))
        ).save();
    }

    @Override
    public void periodic() {
        namespace.update();
    }

    private static double calculateStandardDeviation(double exponent, double distance, int numberOfVisibleTags) {
        return exponent * (distance * distance) / (numberOfVisibleTags * numberOfVisibleTags);
    }

    private static boolean isMeasurementAccurate(PoseEstimate poseEstimate) {
        return poseEstimate.avgTagDist < 4 && poseEstimate.tagCount > 0 && poseEstimate.getMinTagAmbiguity() < 0.3;
    }
}
