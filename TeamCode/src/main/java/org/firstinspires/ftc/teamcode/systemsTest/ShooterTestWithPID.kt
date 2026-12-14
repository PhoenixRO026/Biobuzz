package org.firstinspires.ftc.teamcode.systemsTest

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.library.TimeKeep
import org.firstinspires.ftc.teamcode.robot.Robot

@TeleOp
class ShooterTestWithPID : LinearOpMode() {
    @Configurable
    object TestConfig {
        @JvmField
        var targetRpm = 0.0

    }
    override fun runOpMode() {
        val panelsTelemetry = PanelsTelemetry.telemetry

        val timeKeep = TimeKeep()

        val robot = Robot(hardwareMap)
        waitForStart()

        while (opModeIsActive()) {
            timeKeep.resetDeltaTime()
            robot.shooter.goToRpm(TestConfig.targetRpm)
            robot.transfer.power = gamepad1.left_trigger.toDouble() - gamepad1.right_trigger.toDouble()
            robot.intake.power = gamepad1.left_trigger.toDouble() - gamepad1.right_trigger.toDouble()
            robot.shooter.updateRpm(timeKeep.deltaTime)
            panelsTelemetry.addData("currentRpm Rhino", robot.shooter.currentRpm)
            panelsTelemetry.addData("targetRpm Rhino", TestConfig.targetRpm)
            panelsTelemetry.addData("shoosterPower Rhino", robot.shooter.shooterPower)
            panelsTelemetry.update(telemetry)
        }
    }
}