package org.firstinspires.ftc.teamcode.library

import com.pedropathing.math.Pose

const val turretOffsetFromRobot = 66.994 / 25.5
const val limelightOffsetFromTurret = 159.601 / 25.4

fun limelightToRobotPos(limelightPose: Pose, turretHeadingDiff: Double): Pose {
    return limelightPose.toTurretPos(turretHeadingDiff).toRobotPose()
}

// Preserve the FTC-to-Pedro transform previously supplied by FTCCoordinates.
fun ftcToPedro(x: Double, y: Double, yaw: Double) =
    Pose(72.0 + y, 72.0 - x, yaw - Math.PI / 2)

fun Pose.toRobotPose(): Pose = compose(Pose(turretOffsetFromRobot, 0.0))

fun Pose.toTurretPos(turretHeadingDiff: Double): Pose =
    compose(Pose(-limelightOffsetFromTurret, 0.0, -turretHeadingDiff))
