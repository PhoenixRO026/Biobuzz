package org.firstinspires.ftc.teamcode.utility

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.library.TimeKeep

@TeleOp
class ServoTest : LinearOpMode() {
    override fun runOpMode() {
        val servo = hardwareMap.get(Servo::class.java, "finger")
        val timekeep = TimeKeep()
        waitForStart()

        servo.position = 0.5

        while (opModeIsActive()) {
            timekeep.resetDeltaTime()
            if (gamepad1.right_trigger_pressed) {
                servo.position += 0.1 * timekeep.deltaTime.asS
            }
            if (gamepad1.left_trigger_pressed) {
                servo.position -= 0.1 * timekeep.deltaTime.asS
            }
            telemetry.addData("position", servo.position)
            telemetry.update()
        }
    }
}