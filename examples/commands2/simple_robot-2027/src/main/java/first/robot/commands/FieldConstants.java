// Copyright (c) 2025-2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.commands;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Contains information for location of field element and other useful reference points.
 *
 * <p>NOTE: All constants are defined relative to the field coordinate system, and from the
 * perspective of the blue alliance station
 */
public class FieldConstants {
  public static final FieldType fieldType = FieldType.WELDED;

  // AprilTag related constants
  public static final Field aprilTagLayout =
      Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK);
  public static final int aprilTagCount = aprilTagLayout.getTags().size();
  public static final double aprilTagWidth = Inches.of(6.5).in(Meters);

  // Field dimensions
  public static final double fieldLength = aprilTagLayout.getFieldLength();
  public static final double fieldWidth = aprilTagLayout.getFieldWidth();

  // Fuel dimensions
  public static final double fuelDiameter = Inches.of(5.91).in(Meters);

  /**
   * Officially defined and relevant vertical lines found on the field (defined by X-axis offset)
   */
  public static class LinesVertical {
    public static final double center = fieldLength / 2.0;
    public static final double starting = aprilTagLayout.getTagPose(26).get().getX();
    public static final double allianceZone = starting;
    public static final double hubCenter =
        aprilTagLayout.getTagPose(26).get().getX() + Hub.width / 2.0;
    public static final double neutralZoneNear = center - Inches.of(120).in(Meters);
    public static final double neutralZoneFar = center + Inches.of(120).in(Meters);
    public static final double oppHubCenter =
        aprilTagLayout.getTagPose(4).get().getX() + Hub.width / 2.0;
    public static final double oppAllianceZone = aprilTagLayout.getTagPose(10).get().getX();
  }

  /**
   * Officially defined and relevant horizontal lines found on the field (defined by Y-axis offset)
   *
   * <p>NOTE: The field element start and end are always left to right from the perspective of the
   * alliance station
   */
  public static class LinesHorizontal {
    public static final double center = fieldWidth / 2.0;

    // Right of hub
    public static final double rightBumpStart = Hub.nearRightCorner.getY();
    public static final double rightBumpEnd = rightBumpStart - RightBump.width;
    public static final double rightBumpMiddle = (rightBumpStart + rightBumpEnd) / 2.0;
    public static final double rightTrenchOpenStart = rightBumpEnd - Inches.of(12.0).in(Meters);
    public static final double rightTrenchOpenEnd = 0;

    // Left of hub
    public static final double leftBumpEnd = Hub.nearLeftCorner.getY();
    public static final double leftBumpStart = leftBumpEnd + LeftBump.width;
    public static final double leftBumpMiddle = (leftBumpStart + leftBumpEnd) / 2.0;
    public static final double leftTrenchOpenEnd = leftBumpStart + Inches.of(12.0).in(Meters);
    public static final double leftTrenchOpenStart = fieldWidth;
  }

  /** Hub related constants */
  public static class Hub {
    // Dimensions
    public static final double width = Inches.of(47.0).in(Meters);
    public static final double height =
        Inches.of(72.0).in(Meters); // includes the catcher at the top
    public static final double innerWidth = Inches.of(41.7).in(Meters);
    public static final double innerHeight = Inches.of(56.5).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation3d topCenterPoint =
        new Translation3d(
            aprilTagLayout.getTagPose(26).get().getX() + width / 2.0, fieldWidth / 2.0, height);
    public static final Translation3d innerCenterPoint =
        new Translation3d(
            aprilTagLayout.getTagPose(26).get().getX() + width / 2.0,
            fieldWidth / 2.0,
            innerHeight);

    public static final Translation2d nearLeftCorner =
        new Translation2d(topCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 + width / 2.0);
    public static final Translation2d nearRightCorner =
        new Translation2d(topCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 - width / 2.0);
    public static final Translation2d farLeftCorner =
        new Translation2d(topCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 + width / 2.0);
    public static final Translation2d farRightCorner =
        new Translation2d(topCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 - width / 2.0);

    // Relevant reference points on the opposite side
    public static final Translation3d oppTopCenterPoint =
        new Translation3d(
            aprilTagLayout.getTagPose(4).get().getX() + width / 2.0, fieldWidth / 2.0, height);
    public static final Translation2d oppNearLeftCorner =
        new Translation2d(oppTopCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 + width / 2.0);
    public static final Translation2d oppNearRightCorner =
        new Translation2d(oppTopCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 - width / 2.0);
    public static final Translation2d oppFarLeftCorner =
        new Translation2d(oppTopCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 + width / 2.0);
    public static final Translation2d oppFarRightCorner =
        new Translation2d(oppTopCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 - width / 2.0);

    // Hub faces
    public static final Pose2d nearFace = aprilTagLayout.getTagPose(26).get().toPose2d();
    public static final Pose2d farFace = aprilTagLayout.getTagPose(20).get().toPose2d();
    public static final Pose2d rightFace = aprilTagLayout.getTagPose(18).get().toPose2d();
    public static final Pose2d leftFace = aprilTagLayout.getTagPose(21).get().toPose2d();
  }

  /** Left Bump related constants */
  public static class LeftBump {
    // Dimensions
    public static final double width = Inches.of(73.0).in(Meters);
    public static final double height = Inches.of(6.513).in(Meters);
    public static final double depth = Inches.of(44.4).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation2d nearLeftCorner =
        new Translation2d(LinesVertical.hubCenter - width / 2, Inches.of(255).in(Meters));
    public static final Translation2d nearRightCorner = Hub.nearLeftCorner;
    public static final Translation2d farLeftCorner =
        new Translation2d(LinesVertical.hubCenter + width / 2, Inches.of(255).in(Meters));
    public static final Translation2d farRightCorner = Hub.farLeftCorner;

    // Relevant reference points on opposing side
    public static final Translation2d oppNearLeftCorner =
        new Translation2d(LinesVertical.hubCenter - width / 2, Inches.of(255).in(Meters));
    public static final Translation2d oppNearRightCorner = Hub.oppNearLeftCorner;
    public static final Translation2d oppFarLeftCorner =
        new Translation2d(LinesVertical.hubCenter + width / 2, Inches.of(255).in(Meters));
    public static final Translation2d oppFarRightCorner = Hub.oppFarLeftCorner;
  }

  /** Right Bump related constants */
  public static class RightBump {
    // Dimensions
    public static final double width = Inches.of(73.0).in(Meters);
    public static final double height = Inches.of(6.513).in(Meters);
    public static final double depth = Inches.of(44.4).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation2d nearLeftCorner =
        new Translation2d(LinesVertical.hubCenter + width / 2, Inches.of(255).in(Meters));
    public static final Translation2d nearRightCorner = Hub.nearLeftCorner;
    public static final Translation2d farLeftCorner =
        new Translation2d(LinesVertical.hubCenter - width / 2, Inches.of(255).in(Meters));
    public static final Translation2d farRightCorner = Hub.farLeftCorner;

    // Relevant reference points on opposing side
    public static final Translation2d oppNearLeftCorner =
        new Translation2d(LinesVertical.hubCenter + width / 2, Inches.of(255).in(Meters));
    public static final Translation2d oppNearRightCorner = Hub.oppNearLeftCorner;
    public static final Translation2d oppFarLeftCorner =
        new Translation2d(LinesVertical.hubCenter - width / 2, Inches.of(255).in(Meters));
    public static final Translation2d oppFarRightCorner = Hub.oppFarLeftCorner;
  }

  /** Left Trench related constants */
  public static class LeftTrench {
    // Dimensions
    public static final double width = Inches.of(65.65).in(Meters);
    public static final double depth = Inches.of(47.0).in(Meters);
    public static final double height = Inches.of(40.25).in(Meters);
    public static final double openingWidth = Inches.of(50.34).in(Meters);
    public static final double openingHeight = Inches.of(22.25).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation3d openingTopLeft =
        new Translation3d(LinesVertical.hubCenter, fieldWidth, openingHeight);
    public static final Translation3d openingTopRight =
        new Translation3d(LinesVertical.hubCenter, fieldWidth - openingWidth, openingHeight);

    // Relevant reference points on opposing side
    public static final Translation3d oppOpeningTopLeft =
        new Translation3d(LinesVertical.oppHubCenter, fieldWidth, openingHeight);
    public static final Translation3d oppOpeningTopRight =
        new Translation3d(LinesVertical.oppHubCenter, fieldWidth - openingWidth, openingHeight);
  }

  public static class RightTrench {
    // Dimensions
    public static final double width = Inches.of(65.65).in(Meters);
    public static final double depth = Inches.of(47.0).in(Meters);
    public static final double height = Inches.of(40.25).in(Meters);
    public static final double openingWidth = Inches.of(50.34).in(Meters);
    public static final double openingHeight = Inches.of(22.25).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation3d openingTopLeft =
        new Translation3d(LinesVertical.hubCenter, openingWidth, openingHeight);
    public static final Translation3d openingTopRight =
        new Translation3d(LinesVertical.hubCenter, 0, openingHeight);

    // Relevant reference points on opposing side
    public static final Translation3d oppOpeningTopLeft =
        new Translation3d(LinesVertical.oppHubCenter, openingWidth, openingHeight);
    public static final Translation3d oppOpeningTopRight =
        new Translation3d(LinesVertical.oppHubCenter, 0, openingHeight);
  }

  /** Tower related constants */
  public static class Tower {
    // Dimensions
    public static final double width = Inches.of(49.25).in(Meters);
    public static final double depth = Inches.of(45.0).in(Meters);
    public static final double height = Inches.of(78.25).in(Meters);
    public static final double innerOpeningWidth = Inches.of(32.250).in(Meters);
    public static final double frontFaceX = Inches.of(43.51).in(Meters);

    public static final double uprightHeight = Inches.of(72.1).in(Meters);

    // Rung heights from the floor
    public static final double lowRungHeight = Inches.of(27.0).in(Meters);
    public static final double midRungHeight = Inches.of(45.0).in(Meters);
    public static final double highRungHeight = Inches.of(63.0).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation2d centerPoint =
        new Translation2d(frontFaceX, aprilTagLayout.getTagPose(31).get().getY());
    public static final Translation2d leftUpright =
        new Translation2d(
            frontFaceX,
            (aprilTagLayout.getTagPose(31).get().getY())
                + innerOpeningWidth / 2
                + Inches.of(0.75).in(Meters));
    public static final Translation2d rightUpright =
        new Translation2d(
            frontFaceX,
            (aprilTagLayout.getTagPose(31).get().getY())
                - innerOpeningWidth / 2
                - Inches.of(0.75).in(Meters));

    // Relevant reference points on opposing side
    public static final Translation2d oppCenterPoint =
        new Translation2d(fieldLength - frontFaceX, aprilTagLayout.getTagPose(15).get().getY());
    public static final Translation2d oppLeftUpright =
        new Translation2d(
            fieldLength - frontFaceX,
            (aprilTagLayout.getTagPose(15).get().getY())
                + innerOpeningWidth / 2
                + Inches.of(0.75).in(Meters));
    public static final Translation2d oppRightUpright =
        new Translation2d(
            fieldLength - frontFaceX,
            (aprilTagLayout.getTagPose(15).get().getY())
                - innerOpeningWidth / 2
                - Inches.of(0.75).in(Meters));
  }

  public static class Depot {
    // Dimensions
    public static final double width = Inches.of(42.0).in(Meters);
    public static final double depth = Inches.of(27.0).in(Meters);
    public static final double height = Inches.of(1.125).in(Meters);
    public static final double distanceFromCenterY = Inches.of(75.93).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation3d depotCenter =
        new Translation3d(depth, (fieldWidth / 2) + distanceFromCenterY, height);
    public static final Translation3d leftCorner =
        new Translation3d(depth, (fieldWidth / 2) + distanceFromCenterY + (width / 2), height);
    public static final Translation3d rightCorner =
        new Translation3d(depth, (fieldWidth / 2) + distanceFromCenterY - (width / 2), height);
  }

  public static class Outpost {
    // Dimensions
    public static final double width = Inches.of(31.8).in(Meters);
    public static final double openingDistanceFromFloor = Inches.of(28.1).in(Meters);
    public static final double height = Inches.of(7.0).in(Meters);

    // Relevant reference points on alliance side
    public static final Translation2d centerPoint =
        new Translation2d(0, aprilTagLayout.getTagPose(29).get().getY());
  }

  public enum FieldType {
    ANDYMARK("andymark"),
    WELDED("welded");

    private final String jsonFolder;

    FieldType(String s) {
      this.jsonFolder = s;
    }
  }
}
