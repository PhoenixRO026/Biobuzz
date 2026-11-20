package org.firstinspires.ftc.teamcode.utility

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.library.TimeKeep

@TeleOp
class ServoSync : LinearOpMode() {
    override fun runOpMode() {
        val servoLeft = hardwareMap.get(Servo::class.java, "turretServoLeft")
        val servoRight = hardwareMap.get(Servo::class.java, "turretServoRight")
        val timekeep = TimeKeep()
        waitForStart()
        while (opModeIsActive()) {
            timekeep.resetDeltaTime()
            if (gamepad1.right_trigger_pressed) {
                servoLeft.position += 0.01 * timekeep.deltaTime.asS
            }
            if (gamepad1.left_trigger_pressed) {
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