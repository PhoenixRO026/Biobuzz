package org.firstinspires.ftc.teamcode.systemsTest

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.library.TimeKeep
import org.firstinspires.ftc.teamcode.library.buttons.ButtonReader
import org.firstinspires.ftc.teamcode.robot.Robot
import kotlin.math.abs

@TeleOp
class ShooterTestWithoutPID : LinearOpMode() {
    @Configurable
    object OpenLoopConfig {
        @JvmField @Volatile var shooterPower = 0.0
        @JvmField @Volatile var feedSeconds = 1.5
    }

    private enum class Feed { IDLE, COLLECT, OPENING, SHOOTING }

    override fun runOpMode() {
        val robot = Robot(hardwareMap)
        val shooter = robot.shooter
        val panels = PanelsTelemetry.telemetry
        val time = TimeKeep()
        val timer = ElapsedTime()
        var feed = Feed.IDLE
        var shotSeconds = 0.0
        var lastShot = "No Square press yet"

        telemetry.addLine("Cross toggle collection | Square shoot | Circle stop feed")
        telemetry.addLine("L2 / R2 aim | Panels: OpenLoopConfig.shooterPower")
        telemetry.update()
        waitForStart()
        if (isStopRequested) return

        val collect = ButtonReader { gamepad1.a }
        val shoot = ButtonReader { gamepad1.x }
        shooter.closeFinger()
        shooter.turretGoToAngle(0.0)
        robot.intake.rampUp()

        try {
            while (opModeIsActive()) {
                time.resetDeltaTime()
                collect.readValue()
                shoot.readValue()

                val requested = OpenLoopConfig.shooterPower
                val power = if (requested.isFinite()) requested.coerceIn(0.0, 1.0) else 0.0
                shooter.shooterPower = power

                // Increment the servo command directly. Both servos share the
                // limits in Shooter, and retain their last position on release.
                val turn = (gamepad1.right_trigger - gamepad1.left_trigger).toDouble()
                if (abs(turn) > 0.05) {
                    shooter.turretPosition += turn * 0.20 * time.deltaTime.asS.coerceAtMost(0.05)
                }

                val firing = feed == Feed.OPENING || feed == Feed.SHOOTING
                val squarePressed = shoot.wasJustPressed()
                if (squarePressed) {
                    lastShot = when {
                        gamepad1.b -> "Blocked: Circle held"
                        firing -> "Ignored: already firing"
                        power <= 0.0 -> "Blocked: set OpenLoopConfig.shooterPower above zero"
                        else -> "Accepted"
                    }
                }
                when {
                    gamepad1.b || (firing && power <= 0.0) -> feed = Feed.IDLE
                    feed == Feed.OPENING -> {
                        if (timer.milliseconds() >= 100.0) {
                            feed = Feed.SHOOTING
                            timer.reset()
                        }
                    }
                    feed == Feed.SHOOTING -> {
                        if (timer.seconds() >= shotSeconds) feed = Feed.IDLE
                    }
                    squarePressed && power > 0.0 -> {
                        val seconds = OpenLoopConfig.feedSeconds
                        shotSeconds = if (seconds.isFinite()) seconds.coerceIn(0.1, 5.0) else 1.5
                        feed = Feed.OPENING
                        timer.reset()
                    }
                    collect.wasJustPressed() -> {
                        feed = if (feed == Feed.COLLECT) Feed.IDLE else Feed.COLLECT
                    }
                }

                when (feed) {
                    Feed.IDLE -> {
                        robot.intake.stopIntake()
                        robot.transfer.stopTransfer()
                        shooter.closeFinger()
                    }
                    Feed.COLLECT -> {
                        shooter.closeFinger()
                        robot.intake.startIntake()
                        robot.transfer.slowTransfer()
                    }
                    Feed.OPENING -> {
                        // Unload the finger while it swings clear.
                        robot.intake.stopIntake()
                        robot.transfer.stopTransfer()
                        shooter.openFinger()
                    }
                    Feed.SHOOTING -> {
                        shooter.openFinger()
                        robot.intake.startIntake()
                        robot.transfer.startTransfer()
                    }
                }

                panels.addData("Cross collect | Square shoot | Circle cancel", feed.name)
                panels.addData("Last Square press", lastShot)
                panels.addData("Finger command", shooter.fingerPosition)
                panels.addData("Measured RPM", shooter.currentRpm)
                panels.addData("Shooter power", shooter.shooterPower)
                panels.addData("Turret position", shooter.turretPosition)
                panels.update(telemetry)
            }
        } finally {
            robot.intake.stopIntake()
            robot.transfer.stopTransfer()
            shooter.closeFinger()
            shooter.shooterPower = 0.0
        }
    }
}
