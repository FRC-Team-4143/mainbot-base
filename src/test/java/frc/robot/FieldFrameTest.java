package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.field.FieldConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** The field frame: tags, field size and field centre must agree with each other. */
class FieldFrameTest {

    @Test
    void everyAprilTagIsOnTheField() {
        assertTrue(FieldConstants.FIELD.hasTags());
        for (var tag : FieldConstants.FIELD.getTags()) {
            // Tags are listed in the frame of the file, so ask for each one in our frame. Tags can
            // sit on the walls, so shrink toward the centre by 1 % before checking.
            Pose2d pose = FieldConstants.FIELD.getTagPose(tag.getID()).orElseThrow().toPose2d();
            var inset =
                    pose.getTranslation()
                            .minus(FieldConstants.FIELD_CENTER)
                            .times(0.99)
                            .plus(FieldConstants.FIELD_CENTER);
            assertTrue(
                    FieldConstants.isOnField(new Pose2d(inset, Rotation2d.ZERO)),
                    "tag " + tag.getID() + " is off the field at " + pose);
        }
    }

    @Test
    void fieldEdges() {
        assertTrue(
                FieldConstants.isOnField(new Pose2d(FieldConstants.FIELD_CENTER, Rotation2d.ZERO)));
        assertFalse(FieldConstants.isOnField(new Pose2d(-20.0, 0.0, Rotation2d.ZERO)));
        assertEquals(FieldConstants.FIELD_LENGTH / 2.0, FieldConstants.FIELD_CENTER.getX(), 1e-9);
    }
}
