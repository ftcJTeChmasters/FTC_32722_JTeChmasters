package org.firstinspires.ftc.teamcode.robot.control;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.VirtualWallConfig;
import org.firstinspires.ftc.teamcode.config.VirtualWallConfig.Point;
import org.firstinspires.ftc.teamcode.config.VirtualWallConfig.Zone;

/**
 * Limits requested motion that would move the oriented chassis into a zone.
 */
public final class VirtualWallController {
    private static final double EPSILON = 1e-9;

    private VirtualWallController() { }

    public static Result constrain(
            double fieldX,
            double fieldY,
            double poseX,
            double poseY,
            double headingRadians,
            double velocityX,
            double velocityY,
            double turn,
            double requestedSpeedScale
    ) {
        double limitedX = fieldX;
        double limitedY = fieldY;
        double limitedTurn = turn;
        double appliedScale = 1.0;
        String nearestZone = "";

        for (Zone zone : VirtualWallConfig.getZones()) {
            Boundary boundary = zone.shape == VirtualWallConfig.Shape.LINE
                    ? getLineBoundary(zone, poseX, poseY)
                    : getPolygonBoundary(zone, poseX, poseY);

            double nx = boundary.normalX;
            double ny = boundary.normalY;
            double footprintRadius = footprintRadius(nx, ny, headingRadians);
            double clearance = boundary.signedDistance - footprintRadius - VirtualWallConfig.CLEARANCE_CM;
            double requestedToward = Math.max(0.0, -(limitedX * nx + limitedY * ny));
            if (requestedToward > EPSILON) {
                double actualTowardSpeed = Math.max(0.0, -(velocityX * nx + velocityY * ny));
                double requestedTowardSpeed = requestedToward
                        * requestedSpeedScale
                        * RobotConstants.VIRTUAL_WALL_MAX_SPEED_ESTIMATE_CM_PER_SECOND;
                double predictedTowardSpeed = Math.max(actualTowardSpeed, requestedTowardSpeed);
                double stoppingDistance = predictedTowardSpeed * RobotConstants.VIRTUAL_WALL_REACTION_TIME_SECONDS
                        + predictedTowardSpeed * predictedTowardSpeed
                        / (2.0 * RobotConstants.VIRTUAL_WALL_MAX_DECELERATION_CM_PER_SECOND_SQUARED);
                if (clearance < stoppingDistance) {
                    double availableDistance = Math.max(0.0, clearance);
                    double deceleration = RobotConstants.VIRTUAL_WALL_MAX_DECELERATION_CM_PER_SECOND_SQUARED;
                    double reactionTime = RobotConstants.VIRTUAL_WALL_REACTION_TIME_SECONDS;
                    double safeSpeed = Math.sqrt(
                            deceleration * deceleration * reactionTime * reactionTime
                                    + 2.0 * deceleration * availableDistance
                    ) - deceleration * reactionTime;
                    double scale = predictedTowardSpeed <= EPSILON
                            ? 1.0
                            : Math.min(1.0, Math.max(0.0, safeSpeed / predictedTowardSpeed));
                    limitedX += nx * requestedToward * (1.0 - scale);
                    limitedY += ny * requestedToward * (1.0 - scale);
                    if (scale < appliedScale) {
                        appliedScale = scale;
                        nearestZone = zone.id;
                    }
                }
            }

            double rotationClearance = boundary.signedDistance - footprintRadius
                    - VirtualWallConfig.CLEARANCE_CM;
            double minimumAllowedClearance = Math.min(0.0, rotationClearance);
            double headingDelta = -limitedTurn
                    * Math.toRadians(RobotConstants.VIRTUAL_WALL_MAX_TURN_RATE_DEGREES_PER_SECOND)
                    * RobotConstants.VIRTUAL_WALL_REACTION_TIME_SECONDS;
            if (Math.abs(headingDelta) > EPSILON) {
                double safeFraction = 0.0;
                double unsafeFraction = 0.0;
                for (int step = 1; step <= 32; step++) {
                    double fraction = step / 32.0;
                    double candidateRadius = footprintRadius(
                            nx,
                            ny,
                            headingRadians + headingDelta * fraction
                    );
                    if (boundary.signedDistance - candidateRadius - VirtualWallConfig.CLEARANCE_CM
                            >= minimumAllowedClearance) {
                        safeFraction = fraction;
                    } else {
                        unsafeFraction = fraction;
                        break;
                    }
                }
                if (unsafeFraction > 0.0) {
                    for (int iteration = 0; iteration < 16; iteration++) {
                        double fraction = (safeFraction + unsafeFraction) / 2.0;
                        double candidateRadius = footprintRadius(
                                nx,
                                ny,
                                headingRadians + headingDelta * fraction
                        );
                        if (boundary.signedDistance - candidateRadius - VirtualWallConfig.CLEARANCE_CM
                                >= minimumAllowedClearance) {
                            safeFraction = fraction;
                        } else {
                            unsafeFraction = fraction;
                        }
                    }
                    limitedTurn *= safeFraction;
                    if (safeFraction < appliedScale) {
                        appliedScale = safeFraction;
                        nearestZone = zone.id;
                    }
                }
            }
        }

        return new Result(limitedX, limitedY, limitedTurn, appliedScale, nearestZone);
    }

    private static double footprintRadius(double normalX, double normalY, double headingRadians) {
        return Math.abs(normalX * Math.cos(headingRadians) + normalY * Math.sin(headingRadians))
                * RobotConstants.ROBOT_HALF_LENGTH_CM
                + Math.abs(-normalX * Math.sin(headingRadians) + normalY * Math.cos(headingRadians))
                * RobotConstants.ROBOT_HALF_WIDTH_CM;
    }

    private static Boundary getPolygonBoundary(Zone zone, double centerX, double centerY) {
        boolean inside = pointInsidePolygon(centerX, centerY, zone.points);
        double nearestX = 0.0;
        double nearestY = 0.0;
        double nearestDistanceSquared = Double.POSITIVE_INFINITY;
        int nearestEdgeIndex = 0;
        for (int index = 0; index < zone.points.size(); index++) {
            Point start = zone.points.get(index);
            Point end = zone.points.get((index + 1) % zone.points.size());
            double[] candidate = closestPointOnSegment(centerX, centerY, start, end);
            double dx = centerX - candidate[0];
            double dy = centerY - candidate[1];
            double distanceSquared = dx * dx + dy * dy;
            if (distanceSquared < nearestDistanceSquared) {
                nearestDistanceSquared = distanceSquared;
                nearestX = candidate[0];
                nearestY = candidate[1];
                nearestEdgeIndex = index;
            }
        }

        double dx = centerX - nearestX;
        double dy = centerY - nearestY;
        double distance = Math.sqrt(nearestDistanceSquared);
        double normalX;
        double normalY;
        if (distance <= EPSILON) {
            Point edgeStart = zone.points.get(nearestEdgeIndex);
            Point edgeEnd = zone.points.get((nearestEdgeIndex + 1) % zone.points.size());
            double edgeX = edgeEnd.x - edgeStart.x;
            double edgeY = edgeEnd.y - edgeStart.y;
            double edgeLength = Math.hypot(edgeX, edgeY);
            double orientation = polygonSignedArea(zone.points) >= 0.0 ? 1.0 : -1.0;
            normalX = orientation * edgeY / edgeLength;
            normalY = -orientation * edgeX / edgeLength;
        } else if (inside) {
            normalX = -dx / distance;
            normalY = -dy / distance;
        } else {
            normalX = dx / distance;
            normalY = dy / distance;
        }
        return new Boundary(normalX, normalY, inside ? -distance : distance);
    }

    private static Boundary getLineBoundary(Zone zone, double centerX, double centerY) {
        Point start = zone.points.get(0);
        Point end = zone.points.get(1);
        double[] nearest = closestPointOnSegment(centerX, centerY, start, end);
        double dx = centerX - nearest[0];
        double dy = centerY - nearest[1];
        double distance = Math.hypot(dx, dy);
        double normalX = zone.safeNormalX;
        double normalY = zone.safeNormalY;
        double segmentX = end.x - start.x;
        double segmentY = end.y - start.y;
        double projection = ((centerX - start.x) * segmentX + (centerY - start.y) * segmentY)
                / (segmentX * segmentX + segmentY * segmentY);
        if (projection < 0.0 || projection > 1.0) {
            if (distance > EPSILON) {
                normalX = dx / distance;
                normalY = dy / distance;
            }
            return new Boundary(normalX, normalY, distance);
        }

        double signedDistance = (centerX - start.x) * normalX
                + (centerY - start.y) * normalY;
        return new Boundary(normalX, normalY, signedDistance);
    }

    private static boolean pointInsidePolygon(double x, double y, java.util.List<Point> polygon) {
        boolean inside = false;
        for (int index = 0, previous = polygon.size() - 1; index < polygon.size(); previous = index++) {
            Point currentPoint = polygon.get(index);
            Point previousPoint = polygon.get(previous);
            boolean crosses = (currentPoint.y > y) != (previousPoint.y > y)
                    && x < (previousPoint.x - currentPoint.x) * (y - currentPoint.y)
                    / (previousPoint.y - currentPoint.y) + currentPoint.x;
            if (crosses) {
                inside = !inside;
            }
        }
        return inside;
    }

    private static double polygonSignedArea(java.util.List<Point> polygon) {
        double areaTwice = 0.0;
        for (int index = 0; index < polygon.size(); index++) {
            Point current = polygon.get(index);
            Point next = polygon.get((index + 1) % polygon.size());
            areaTwice += current.x * next.y - next.x * current.y;
        }
        return areaTwice / 2.0;
    }

    private static double[] closestPointOnSegment(double x, double y, Point start, Point end) {
        double segmentX = end.x - start.x;
        double segmentY = end.y - start.y;
        double lengthSquared = segmentX * segmentX + segmentY * segmentY;
        if (lengthSquared <= EPSILON) {
            return new double[]{start.x, start.y};
        }
        double projection = ((x - start.x) * segmentX + (y - start.y) * segmentY) / lengthSquared;
        double clampedProjection = Math.max(0.0, Math.min(1.0, projection));
        return new double[]{
                start.x + clampedProjection * segmentX,
                start.y + clampedProjection * segmentY
        };
    }

    public static final class Result {
        public final double fieldX;
        public final double fieldY;
        public final double turn;
        public final double scale;
        public final String zoneId;

        Result(double fieldX, double fieldY, double turn, double scale, String zoneId) {
            this.fieldX = fieldX;
            this.fieldY = fieldY;
            this.turn = turn;
            this.scale = scale;
            this.zoneId = zoneId;
        }

        public boolean intervened() {
            return scale < 1.0;
        }
    }

    private static final class Boundary {
        final double normalX;
        final double normalY;
        final double signedDistance;

        Boundary(double normalX, double normalY, double signedDistance) {
            this.normalX = normalX;
            this.normalY = normalY;
            this.signedDistance = signedDistance;
        }
    }
}
