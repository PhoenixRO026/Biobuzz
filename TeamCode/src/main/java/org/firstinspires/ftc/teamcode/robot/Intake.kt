package org.firstinspires.ftc.teamcode.robot

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo

class Intake(
    val motor : DcMotorEx,
    val rampServo : Servo
) {
    var power
        get() = motor.power
        set(value) {
            motor.power = value
        }

    fun startIntake() { power = 1.0 }
    fun stopIntake() { power = 0.0 }
    fun reverseIntake() { power = -1.0 }

    fun startIntakeCommand() : Command = instant { startIntake() }
    fun stopIntakeCommand() : Command = instant { stopIntake() }
    fun reverseIntakeCommand() : Command = instant { reverseIntake() }

    fun rampUp() { rampServo.position = 0.7906 }
    fun rampDown() { rampServo.position = 0.1 }

    fun rampUpCommand() : Command = instant { rampUp() }
    fun rampDownCommand() : Command = instant { rampDown() }
}