package org.firstinspires.ftc.teamcode.config;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Field-coordinate keep-out geometry for manual virtual walls and match playback.
 * Coordinates are centimeters in the field frame used by {@link RobotConstants}.
 */
public final class VirtualWallConfig {
    public static final double CLEARANCE_CM = RobotConstants.VIRTUAL_WALL_CLEARANCE_CM;
    private static final int CIRCLE_POLYGON_SIDES = RobotConstants.VIRTUAL_WALL_CIRCLE_POLYGON_SIDES;
    private static final List<Zone> ZONES = Collections.unmodifiableList(createZones());

    private VirtualWallConfig() { }

    public static List<Zone> getZones() {
        return ZONES;
    }

    private static List<Zone> createZones() {
        List<Zone> zones = new ArrayList<>();
        double halfX = RobotConstants.HALF_FIELD_LENGTH_CM;
        double halfY = RobotConstants.HALF_FIELD_WIDTH_CM;

        zones.add(Zone.line("field-east", halfX, -halfY, halfX, halfY, -1.0, 0.0));
        zones.add(Zone.line("field-west", -halfX, halfY, -halfX, -halfY, 1.0, 0.0));
        zones.add(Zone.line("field-far", -halfX, halfY, halfX, halfY, 0.0, -1.0));
        zones.add(Zone.line("field-audience", halfX, -halfY, -halfX, -halfY, 0.0, 1.0));

        double supportX = RobotConstants.HIVE_SUPPORT_CENTER_X_CM;
        double supportHalfWidth = RobotConstants.HIVE_SUPPORT_COLLISION_RADIUS_CM;
        double supportHalfLength = RobotConstants.HIVE_SUPPORT_HALF_LENGTH_CM
                + RobotConstants.HIVE_SUPPORT_COLLISION_RADIUS_CM;
        zones.add(Zone.rectangle(
                "hive-support-left",
                -supportX - supportHalfWidth,
                -supportHalfLength,
                -supportX + supportHalfWidth,
                supportHalfLength
        ));
        zones.add(Zone.rectangle(
                "hive-support-right",
                supportX - supportHalfWidth,
                -supportHalfLength,
                supportX + supportHalfWidth,
                supportHalfLength
        ));

        addFlower(zones, "flower-blue", RobotConstants.OBSTACLE_BLUE_FLOWER);
        addFlower(zones, "flower-red", RobotConstants.OBSTACLE_RED_FLOWER);
        addFlower(zones, "flower-audience", RobotConstants.OBSTACLE_AUDIENCE_FLOWER);
        addFlower(zones, "flower-far", RobotConstants.OBSTACLE_FAR_WALL_FLOWER);
        return zones;
    }

    private static void addFlower(List<Zone> zones, String id, double[] obstacle) {
        List<Point> points = new ArrayList<>(CIRCLE_POLYGON_SIDES);
        for (int index = 0; index < CIRCLE_POLYGON_SIDES; index++) {
            double angle = 2.0 * Math.PI * index / CIRCLE_POLYGON_SIDES;
            points.add(new Point(
                    obstacle[0] + obstacle[2] * Math.cos(angle),
                    obstacle[1] + obstacle[2] * Math.sin(angle)
            ));
        }
        zones.add(Zone.polygon(id, points));
    }

    public enum Shape {
        LINE,
        RECTANGLE,
        POLYGON
    }

    public static final class Point {
        public final double x;
        public final double y;

        private Point(double x, double y) {
            this.x = x;
            this.y = y;
        }
    }

    public static final class Zone {
        public final String id;
        public final Shape shape;
        public final List<Point> points;
        public final double safeNormalX;
        public final double safeNormalY;

        private Zone(
                String id,
                Shape shape,
                List<Point> points,
                double safeNormalX,
                double safeNormalY
        ) {
            this.id = id;
            this.shape = shape;
            this.points = Collections.unmodifiableList(new ArrayList<>(points));
            this.safeNormalX = safeNormalX;
            this.safeNormalY = safeNormalY;
        }

        private static Zone line(
                String id,
                double startX,
                double startY,
                double endX,
                double endY,
                double safeNormalX,
                double safeNormalY
        ) {
            List<Point> points = new ArrayList<>(2);
            points.add(new Point(startX, startY));
            points.add(new Point(endX, endY));
            return new Zone(id, Shape.LINE, points, safeNormalX, safeNormalY);
        }

        private static Zone rectangle(
                String id,
                double minimumX,
                double minimumY,
                double maximumX,
                double maximumY
        ) {
            List<Point> points = new ArrayList<>(4);
            points.add(new Point(minimumX, minimumY));
            points.add(new Point(maximumX, minimumY));
            points.add(new Point(maximumX, maximumY));
            points.add(new Point(minimumX, maximumY));
            return new Zone(id, Shape.RECTANGLE, points, 0.0, 0.0);
        }

        private static Zone polygon(String id, List<Point> points) {
            return new Zone(id, Shape.POLYGON, points, 0.0, 0.0);
        }
    }
}
