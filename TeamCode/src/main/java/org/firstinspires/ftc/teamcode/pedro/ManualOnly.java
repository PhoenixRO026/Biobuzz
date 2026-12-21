package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.PathTracker;
import java.util.Collections;
import java.util.Map;

/** Keep manual drive available without running closed-loop paths on guessed gains. */
final class ManualOnly implements Algorithm {
    private IllegalStateException untuned() {
        return new IllegalStateException("Run Foresight AutoTune and set Constants.foresightConfig first");
    }

    public DrivePowers calculatePath(Drivetrain d, PathTracker p, MotionState s, double dt) {
        throw untuned();
    }

    public DrivePowers calculateHold(Drivetrain d, Pose p, MotionState s, boolean scale, double dt) {
        throw untuned();
    }

    public double completion() { return 0; }
    public Pose closestPose() { throw untuned(); }
    public Vector2D closestTangent() { throw untuned(); }
    public Vector2D closestNormal() { throw untuned(); }
    public double curvature() { throw untuned(); }
    public double remainingDistance() { throw untuned(); }
    public boolean atParametricEnd() { return false; }
    public void reset() {}
    public boolean isBusy() { return false; }
    public Map<String, Object> debug() { return Collections.singletonMap("status", "Manual only"); }
}
