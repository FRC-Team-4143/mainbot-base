package frc.robot.subsystems.localization;

import com.marswars.auto.AutoManager;
import com.marswars.logging.MwLog;
import com.marswars.proxy_server.ProxyServerThread;
import com.marswars.proxy_server.TagSolutionPacket.TagSolutionData;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import com.marswars.swerve_lib.PhoenixOdometryThread;
import com.marswars.swerve_lib.SwerveMeasurements.SwerveMeasurement;
import frc.robot.field.FieldConstants;
import frc.robot.subsystems.localization.LocalizationConstants.LocalizationStates;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

/** Works out where the robot is on the field from wheel odometry and AprilTag vision. */
public class LocalizationSubsystem extends MwSubsystem<LocalizationStates, LocalizationConstants> {
    private static LocalizationSubsystem instance_ = null;

    private final SwerveSubsystem swerve_ = SwerveSubsystem.getInstance();

    /** Odometry only: drifts, but never jumps */
    private final SwerveDrivePoseEstimator smooth_pose_estimator_;

    /** Odometry corrected by vision: the robot's field pose */
    private final SwerveDrivePoseEstimator field_pose_estimator_;

    private final Field2d field_visualizer_ = new Field2d();

    // getInstance
    public static LocalizationSubsystem getInstance() {
        if (instance_ == null) {
            instance_ = new LocalizationSubsystem();
        }
        return instance_;
    }

    // Constructor
    private LocalizationSubsystem() {
        super(LocalizationStates.FULL, new LocalizationConstants());
        smooth_pose_estimator_ = createEstimator();
        field_pose_estimator_ = createEstimator();
    }

    // reset
    @Override
    public void reset() {
        system_state_ = LocalizationStates.FULL;
    }

    // getIos
    @Override
    public List<SubsystemIoBase> getIos() {
        return List.of();
    }

    // updateLogic
    @Override
    public void updateLogic(double timestamp) {
        // Read both every loop, whatever the state, so old measurements never pile up
        List<SwerveMeasurement> odometry = PhoenixOdometryThread.getInstance().getSwerveSamples();
        List<TagSolutionData> vision = ProxyServerThread.getInstance().getLatestTagSolutions();

        applyOdometry(odometry);
        switch (system_state_) {
            case FULL -> applyVision(vision);
            case ODOMETRY_ONLY -> {}
        }

        MwLog.log(getSubsystemKey() + "SmoothPose", getSmoothPose());
        MwLog.log(getSubsystemKey() + "FieldPose", getFieldPose());
        // Telemetry is a snapshot, so the field is logged again every loop
        field_visualizer_.setRobotPose(getFieldPose());
        Telemetry.log("Field", field_visualizer_);
    }

    // =============================================================================
    // PUBLIC HELPER METHODS
    // =============================================================================

    /**
     * @return the odometry-only pose: drifts over a match, but never jumps
     */
    public Pose2d getSmoothPose() {
        return smooth_pose_estimator_.getEstimatedPosition();
    }

    /**
     * @return the robot's best estimate of where it is on the field
     */
    public Pose2d getFieldPose() {
        return field_pose_estimator_.getEstimatedPosition();
    }

    /**
     * Tells both estimators the robot is somewhere else.
     *
     * @param pose the robot's actual field pose
     */
    public void resetPose(Pose2d pose) {
        smooth_pose_estimator_.resetPose(pose);
        field_pose_estimator_.resetPose(pose);
    }

    /** Resets the pose to where the selected auto starts. */
    public void resetPoseToAutoStart() {
        resetPose(AutoManager.getInstance().getSelectedAuto().getStartPose());
    }

    // =============================================================================
    // PRIVATE HELPER METHODS
    // =============================================================================

    private SwerveDrivePoseEstimator createEstimator() {
        return new SwerveDrivePoseEstimator(
                swerve_.getKinematics(),
                swerve_.getGyroYaw(),
                swerve_.getCurrentModulePositions(),
                Pose2d.ZERO,
                CONSTANTS.ODOMETRY_STD_DEV,
                CONSTANTS.VISION_STD_DEV);
    }

    private void applyOdometry(List<SwerveMeasurement> measurements) {
        for (SwerveMeasurement measurement : measurements) {
            smooth_pose_estimator_.updateWithTime(
                    measurement.timestamp, measurement.gyro_yaw, measurement.module_positions);
            field_pose_estimator_.updateWithTime(
                    measurement.timestamp, measurement.gyro_yaw, measurement.module_positions);
        }
    }

    private void applyVision(List<TagSolutionData> measurements) {
        List<Pose2d> accepted = new ArrayList<>();
        List<Pose2d> rejected = new ArrayList<>();
        for (TagSolutionData measurement : measurements) {
            if (isVisionUsable(measurement.pose, swerve_.getGyroYawRate())) {
                field_pose_estimator_.addVisionMeasurement(
                        measurement.pose, measurement.timestamp.getSeconds());
                accepted.add(measurement.pose);
            } else {
                rejected.add(measurement.pose);
            }
        }
        MwLog.log(getSubsystemKey() + "Vision/Accepted", accepted.toArray(new Pose2d[0]));
        MwLog.log(getSubsystemKey() + "Vision/Rejected", rejected.toArray(new Pose2d[0]));
    }

    /**
     * @param pose where vision thinks the robot is
     * @param yaw_rate how fast the robot is turning (rad/s, either sign)
     * @return true if the measurement is worth using
     */
    boolean isVisionUsable(Pose2d pose, double yaw_rate) {
        return FieldConstants.isOnField(pose)
                && Math.abs(yaw_rate) <= CONSTANTS.MAX_YAW_RATE_FOR_VISION;
    }
}
