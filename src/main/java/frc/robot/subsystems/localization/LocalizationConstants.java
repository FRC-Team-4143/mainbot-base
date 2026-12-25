package frc.robot.subsystems.localization;

import com.marswars.subsystem.MwConstants;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;

public class LocalizationConstants extends MwConstants {

    // =============================================================================
    // ENUMS AND STATE DEFINITIONS
    // =============================================================================

    public enum LocalizationStates {
        /** Wheel odometry and vision */
        FULL,
        /** Wheel odometry only, for when vision can't be trusted */
        ODOMETRY_ONLY
    }

    // =============================================================================
    // POSE ESTIMATOR TRUST
    // =============================================================================
    // Standard deviations: [x (meters), y (meters), theta (radians)]. Bigger = trusted less.

    public final Matrix<N3, N1> ODOMETRY_STD_DEV = VecBuilder.fill(0.1, 0.1, 0.1);
    // Retune: from 2026, when every camera pose was used about 10 times. Each is now used once.
    public final Matrix<N3, N1> VISION_STD_DEV = VecBuilder.fill(0.9, 0.9, 0.9);

    // =============================================================================
    // VISION FILTER
    // =============================================================================

    /** Turning faster than this (rad/s, either way) blurs the cameras, so vision is ignored. */
    public final double MAX_YAW_RATE_FOR_VISION = UnitConversions.degreesToRadians(720.0);
}
