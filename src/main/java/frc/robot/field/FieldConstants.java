package frc.robot.field;

import com.marswars.geometry.AllianceFlipUtil.SymmetryType;
import org.wpilib.fields.Field;
import org.wpilib.fields.Field.OriginPosition;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * This season's field: update {@link #FIELD} and {@link #SYMMETRY} at kickoff.
 *
 * <p>Coordinates are meters from the blue alliance wall's right corner, +X toward red, the same
 * frame Choreo draws paths in. WPILib 2027's own default is the field CENTER with +X toward BLUE.
 * Tags, paths and regions must all use one frame, so if Choreo moves to the new one, change {@link
 * #ORIGIN} and {@link #FIELD_CENTER} here in the same commit as the paths.
 */
public final class FieldConstants {
    private FieldConstants() {}

    /** The frame every pose in this project is in. */
    public static final OriginPosition ORIGIN = OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE;

    /** AprilTags and field size. KICKOFF: change to the new season's field. */
    public static final Field FIELD = loadField(Fields.FRC_2026_REBUILT_WELDED);

    /** How the red side mirrors the blue side. KICKOFF: check the new field's drawings. */
    public static final SymmetryType SYMMETRY = SymmetryType.DIAGONAL;

    public static final double FIELD_LENGTH = FIELD.getFieldLength();
    public static final double FIELD_WIDTH = FIELD.getFieldWidth();
    public static final Translation2d FIELD_CENTER =
            new Translation2d(FIELD_LENGTH / 2.0, FIELD_WIDTH / 2.0);

    /**
     * @param pose a field pose
     * @return true if the pose is inside the field walls
     */
    public static boolean isOnField(Pose2d pose) {
        Translation2d from_center = pose.getTranslation().minus(FIELD_CENTER);
        return Math.abs(from_center.getX()) <= FIELD_LENGTH / 2.0
                && Math.abs(from_center.getY()) <= FIELD_WIDTH / 2.0;
    }

    private static Field loadField(Fields field_id) {
        Field field = Field.loadField(field_id);
        field.setOrigin(ORIGIN);
        return field;
    }
}
