package org.firstinspires.ftc.teamcode.utility

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.pedro.DrawingClone
import org.firstinspires.ftc.teamcode.robot.Robot

@TeleOp(name = "Field Centric Drive", group = "Utility")
class FieldCentricTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val robot = Robot(hardwareMap, Pose(72.0,72.0,0.0))

        telemetry.addLine("Field centric drive ready")
        telemetry.addLine("Press Y after start to reset the field-centric heading")
        telemetry.update()

        waitForStart()
        if (isStopRequested) return

        robot.drive.resetFieldCentric()

        while (opModeIsActive()) {
            robot.follower.update()

            robot.drive.driveFieldCentric(
                -gamepad1.left_stick_y.toDouble(),
                -gamepad1.left_stick_x.toDouble(),
                -gamepad1.right_stick_x.toDouble()
            )

            if (gamepad1.y) {
                robot.drive.resetFieldCentric()
            }

            DrawingClone.drawDebug(robot.follower)

            val pose = robot.follower.pose()
            telemetry.addData("X", "%.1f in", pose.x())
            telemetry.addData("Y", "%.1f in", pose.y())
            telemetry.addData("Heading", "%.1f deg", Math.toDegrees(pose.heading()))
            telemetry.update()
        }

        robot.follower.manual(0.0, 0.0, 0.0)
    }
}
