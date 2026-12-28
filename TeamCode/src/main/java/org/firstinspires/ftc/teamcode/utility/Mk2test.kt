package org.firstinspires.ftc.teamcode.utility

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.library.TimeKeep
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.hardware.PwmControl


@TeleOp
class MK2Test : LinearOpMode() {
    override fun runOpMode() {
        val servoLeft = hardwareMap.get(ServoImplEx::class.java, "turretServoLeft")
        val servoRight = hardwareMap.get(ServoImplEx::class.java, "turretServoRight")
        servoLeft.setPwmRange(PwmControl.PwmRange(500.0, 2500.0))
        servoRight.setPwmRange(PwmControl.PwmRange(500.0, 2500.0))
        val timekeep = TimeKeep()

        waitForStart()

        servoLeft.position = 0.5
        servoRight.position = 0.5

        while (opModeIsActive()) {
            timekeep.resetDeltaTime()
            if (gamepad1.right_trigger >= 0.2) {
                servoLeft.position += 0.01 * timekeep.deltaTime.asS
            }
            if (gamepad1.left_trigger >= 0.2) {
                servoLeft.position -= 0.01 * timekeep.deltaTime.asS
            }
            if (gamepad1.right_bumper) {
                servoRight.position += 0.01 * timekeep.deltaTime.asS
            }
            if (gamepad1.left_bumper) {
                servoRight.position -= 0.01 * timekeep.deltaTime.asS
            }
            telemetry.addData("position", servoLeft.position)
            telemetry.addData("position", servoRight.position)
            telemetry.update()
        }
    }
}