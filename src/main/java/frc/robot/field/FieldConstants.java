package frc.robot.field;

import org.wpilib.fields.Field;
import org.wpilib.fields.Field.OriginPosition;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;

/**
 * This season's field. KICKOFF: update {@link #FIELD}, and pick the new field in Mariner, which
 * generates {@link FieldRegions}.
 *
 * <p>Every pose uses WPILib 2027's frame: meters from the CENTER of the field, +X toward the BLUE
 * wall. So blue drivers face 180 degrees and red drivers face 0. Tags, regions, paths and the
 * vision coprocessor must all use this one frame.
 */
public final class FieldConstants {
    private FieldConstants() {}

    /** AprilTags and field size. */
    public static final Field FIELD = loadField(Fields.FRC_2026_REBUILT_WELDED);

    public static final double FIELD_LENGTH = FIELD.getFieldLength();
    public static final double FIELD_WIDTH = FIELD.getFieldWidth();

    /**
     * @param pose a field pose
     * @return true if the pose is inside the field walls
     */
    public static boolean isOnField(Pose2d pose) {
        return Math.abs(pose.getX()) <= FIELD_LENGTH / 2.0
                && Math.abs(pose.getY()) <= FIELD_WIDTH / 2.0;
    }

    private static Field loadField(Fields field_id) {
        Field field = Field.loadField(field_id);
        field.setOrigin(OriginPosition.FIELD_CENTER);
        return field;
    }
}
