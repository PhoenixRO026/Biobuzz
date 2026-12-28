package org.firstinspires.ftc.teamcode.teleop

import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.math.Pose
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.auto.AutoMemory
import org.firstinspires.ftc.teamcode.library.TimeKeep
import org.firstinspires.ftc.teamcode.library.buttons.ButtonReader
import org.firstinspires.ftc.teamcode.library.buttons.ToggleButtonReader
import org.firstinspires.ftc.teamcode.pedro.DrawingClone
import org.firstinspires.ftc.teamcode.robot.Robot

@TeleOp
open class DsimIRL : LinearOpMode() {
    open val pipeline : Int = 1
    open val goalPose : Pose = Pose(55.0, 135.0, Math.toRadians(90.0))
    open val side : Robot.Alliance = Robot.Alliance.BLUE

    override fun runOpMode() {
        val panelsTelemetry = PanelsTelemetry.telemetry
        val robot = Robot(hardwareMap, AutoMemory.lastAutoPose)
        Scheduler.reset()

        robot.limelight.setPipeline(pipeline)

        val ejectBalls = ButtonReader { gamepad1.b }
        val intakeButton = ButtonReader ({ gamepad1.left_trigger_pressed } )
        val shootBalls = ButtonReader { gamepad1.right_trigger_pressed }
        val rpmToRest = ButtonReader { gamepad1.a }
        val startShooter = ButtonReader { gamepad1.dpad_left }
        val resetOdo = ButtonReader { gamepad2.dpad_down  }
        val ramp = ToggleButtonReader({gamepad1.left_bumper} )
        val buttons = listOf( ejectBalls, intakeButton, shootBalls, rpmToRest, ramp, startShooter, resetOdo)
        val timeKeep = TimeKeep()


        waitForStart()

        var driverCommand : Command? = null
        var ejectStopAtNanos = 0L

        robot.follower.manual(0.0, 0.0, 0.0)
        robot.shooter.closeFinger()
        robot.shooter.turretGoToAngle(0.5)
        robot.intake.rampUp()

        while (opModeIsActive()) {

            // Updates & Reads

            buttons.forEach { it.readValue() }
            timeKeep.resetDeltaTime()

            robot.follower.update()
            robot.limelight.updateHeadingError()
            robot.limelight.updateDistance()

            val targetRpm = robot.shooter.neededRpm(robot.distanceFromGoal(side))

            /// Drive

            robot.drive.driveFieldCentric(
                -gamepad1.left_stick_y.toDouble(),
                -gamepad1.left_stick_x.toDouble(),
                -gamepad1.right_stick_x.toDouble()
            )
            if (gamepad1.y) {
                robot.drive.resetFieldCentric()
            }

            // Systems

            if (ramp.state) {
                robot.intake.rampDown()
            }
            else {
                robot.intake.rampUp()
            }

            if (shootBalls.wasJustPressed()) {
                robot.shootStart().schedule()
            } else if (shootBalls.wasJustReleased()) {
                robot.shootStop().schedule()
            } else if (intakeButton.wasJustPressed()) {
                // Match TestDrive's direct motor control and avoid scheduling the
                // intake sequence from this trigger path.
                robot.shooter.closeFinger()
                robot.intake.startIntake()
                robot.transfer.startTransfer()
            } else if (intakeButton.wasJustReleased()){
                robot.intake.stopIntake()
                robot.transfer.stopTransfer()
                robot.shooter.openFinger()
            }



            if (ejectBalls.wasJustPressed()) {
                robot.intake.reverseIntake()
                robot.shooter.openFinger()
                robot.transfer.reverseTransfer()
                ejectStopAtNanos = System.nanoTime() + 500_000_000L
            }

            if (ejectStopAtNanos != 0L && System.nanoTime() >= ejectStopAtNanos) {
                robot.intake.stopIntake()
                robot.transfer.stopTransfer()
                ejectStopAtNanos = 0L
            }

            robot.updateHeading(side)

            if (resetOdo.wasJustPressed()) {
                robot.resetRobotPose()
            }

            robot.decideRpm(side)
            robot.shooter.updateRpm(timeKeep.deltaTime)

            DrawingClone.drawDebug(robot.follower)

            Scheduler.execute()

            panelsTelemetry.addData("rpm", robot.shooter.currentRpm)
            panelsTelemetry.addData("target rpm", robot.shooter.targetRpm)
            panelsTelemetry.addData("shooter power", robot.shooter.shooterPower)
            panelsTelemetry.addData("calculated rpm", targetRpm)
            panelsTelemetry.addLine("-----------------------------------------")
            panelsTelemetry.addData("turret heading error", robot.limelight.headingErrorDeg)
            panelsTelemetry.addData("robot heading", Math.toDegrees(robot.follower.pose().heading()))
            panelsTelemetry.addData("turret heading", robot.shooter.turretAngle)
            panelsTelemetry.addData("needed angle", robot.neededTurretAngle(side))
            panelsTelemetry.addData("turret position", robot.shooter.servo1.position)
            panelsTelemetry.addLine("-----------------------------------------")
            panelsTelemetry.addData("power intake", robot.intake.power)
            panelsTelemetry.addData("power transfer", robot.transfer.power)
            panelsTelemetry.addLine("-----------------------------------------")
            panelsTelemetry.addData("sensor distance", robot.transfer.distance)
            panelsTelemetry.addData("distance camera", robot.limelight.aprilTagDistance)
            panelsTelemetry.addData("distance odometry", robot.distanceFromGoal(side))
            panelsTelemetry.addLine("-----------------------------------------")
            panelsTelemetry.addData("debug all start", Scheduler.isRunning(robot.allStartCommand()))
            panelsTelemetry.addData("debug shoot start", Scheduler.isRunning(robot.shootStart()))

            panelsTelemetry.update(telemetry)
        }
    }
}
