package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.marswars.geometry.AllianceFlipUtil;
import com.marswars.regions.AllianceState;
import com.marswars.regions.Origin;
import com.marswars.swerve_lib.OperatorPerspective;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldRegions;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Tags (WPILib), regions (Mariner) and the driver's forward must all use one field frame. */
class FieldFrameTest {

    @AfterEach
    void forgetTheAlliance() {
        AllianceState.clearOverride();
    }

    @Test
    void marinerAndWpilibDescribeTheSameField() {
        assertEquals(Origin.CENTER, FieldRegions.FIELD.origin());
        assertEquals(FieldConstants.FIELD_LENGTH, FieldRegions.FIELD.lengthMeters(), 0.01);
        assertEquals(FieldConstants.FIELD_WIDTH, FieldRegions.FIELD.widthMeters(), 0.01);
    }

    @Test
    void everyAprilTagIsOnTheField() {
        assertTrue(FieldConstants.FIELD.hasTags());
        for (var tag : FieldConstants.FIELD.getTags()) {
            // Tags can sit on the walls, so shrink toward the center by 1 % before checking
            Pose2d pose = FieldConstants.FIELD.getTagPose(tag.getID()).orElseThrow().toPose2d();
            assertTrue(
                    FieldConstants.isOnField(
                            new Pose2d(pose.getTranslation().times(0.99), Rotation2d.ZERO)),
                    "tag " + tag.getID() + " is off the field at " + pose);
        }
        assertFalse(FieldConstants.isOnField(new Pose2d(-20.0, 0.0, Rotation2d.ZERO)));
    }

    /** Blue's wall is at +X. Everything that knows about alliances has to agree on that. */
    @Test
    void eachDriverStandsInTheirOwnZoneFacingTheField() {
        AllianceFlipUtil.configureFieldGeometry(FieldRegions.FIELD);
        Translation2d blue_wall = new Translation2d(FieldConstants.FIELD_LENGTH / 2 - 0.5, 1.0);
        Translation2d red_wall = AllianceFlipUtil.apply(blue_wall);

        for (Alliance alliance : new Alliance[] {Alliance.BLUE, Alliance.RED}) {
            Translation2d ours = alliance == Alliance.BLUE ? blue_wall : red_wall;
            Translation2d theirs = alliance == Alliance.BLUE ? red_wall : blue_wall;
            AllianceState.overrideForTesting(Optional.of(alliance));
            assertTrue(FieldRegions.ALLIANCE_ZONE.contains(ours), alliance + " wall");
            assertFalse(FieldRegions.ALLIANCE_ZONE.contains(theirs), alliance + " other wall");

            Rotation2d forward = OperatorPerspective.forward(alliance, FieldRegions.FIELD.origin());
            Translation2d stepped = ours.plus(new Translation2d(1.0, forward));
            assertTrue(
                    Math.abs(stepped.getX()) < Math.abs(ours.getX()),
                    alliance + " driver's forward leads off the field");
        }
    }
}
