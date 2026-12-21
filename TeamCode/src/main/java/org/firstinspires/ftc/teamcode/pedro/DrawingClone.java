package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import java.util.ArrayDeque;

/**
 * This is the Drawing class. It handles the drawing of stuff on Panels Dashboard, like the robot.
 *
 * @author Lazar - 19234
 * @version 1.1, 5/19/2025
 */
public class DrawingClone {
    public static final double ROBOT_RADIUS = 9; // woah
    private static final FieldManager panelsField = PanelsField.INSTANCE.getField();

    private static final Style robotLook = new Style(
            "", "#3F51B5", 0.75
    );
    private static final Style historyLook = new Style(
            "", "#4CAF50", 0.75
    );

    /**
     * This prepares Panels Field for using Pedro Offsets
     */
    public static void init() {
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    private static final ArrayDeque<Pose> history = new ArrayDeque<>();
    private static Follower lastFollower;

    public static void drawDebug(Follower follower) {
        if (lastFollower != follower) {
            init();
            history.clear();
            lastFollower = follower;
        }
        Pose pose = follower.pose();
        if (history.size() >= 100) history.removeFirst();
        history.addLast(pose);
        panelsField.setStyle(historyLook);
        Pose prev = history.getFirst();
        for (Pose point : history) {
            panelsField.moveCursor(prev.x(), prev.y());
            panelsField.line(point.x(), point.y());
            prev = point;
        }
        if (follower.following() && follower.currentPath() != null) {
            panelsField.setStyle(robotLook);
            Pose start = follower.currentPath().get(0);
            for (int i = 1; i <= 50; i++) {
                Pose end = follower.currentPath().get(i / 50.0);
                panelsField.moveCursor(start.x(), start.y());
                panelsField.line(end.x(), end.y());
                start = end;
            }
            drawRobot(follower.closestPose(), historyLook);
        }
        drawRobot(pose, robotLook);
        sendPacket();
    }

    public static void drawRobot(Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            return;
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.circle(ROBOT_RADIUS);

        double dx = ROBOT_RADIUS * Math.cos(pose.heading());
        double dy = ROBOT_RADIUS * Math.sin(pose.heading());
        panelsField.moveCursor(pose.x() + dx / 2, pose.y() + dy / 2);
        panelsField.line(pose.x() + dx, pose.y() + dy);
    }

    public static void sendPacket() {
        panelsField.update();
    }
}
