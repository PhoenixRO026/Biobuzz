package org.firstinspires.ftc.teamcode.robot

import com.bylazar.configurables.annotations.Configurable
import com.commonlibs.units.Duration
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.teamcode.library.controller.PIDController
import kotlin.math.abs
import kotlin.math.pow
import kotlin.time.Instant

class Shooter(
    val motor : DcMotorEx,
    val servo1 : Servo,
    val servo2 : Servo,
    val finger : Servo,
    val voltageSensor : VoltageSensor,
    val motorEncoder : DcMotorEx,
) {
    @Configurable
    object ShooterConfig {
        @JvmField
        var controllerRpm = PIDController(
            kP = 0.0025,
            kD = 0.00,
            kI = 0.00,
            stabilityThreshold = 50.0
        )
        @JvmField var kS = 1.05
        @JvmField var kV = 0.00178
        @JvmField var servoRange = 360.0
        @JvmField var gearRatio = 1.0
        @JvmField var maxFinalDegrees = servoRange * gearRatio // 324
        @JvmField var targetRpmTolerance = 50.0

        @JvmField var fingerOpen = 0.6683
        @JvmField var fingerClose = 0.4567
    }
    var shooterState = false

    fun servoToDeg(servoPos: Double): Double {
        return (servoPos - 0.5) * ShooterConfig.maxFinalDegrees
    }

    fun degToServo(deg: Double): Double {
        return deg / ShooterConfig.maxFinalDegrees + 0.5
    }

    var targetRpm = 0.0
    var autoRpm = 0.0
    // The flywheel encoder is plugged into motorLF. Undo the SDK drive direction
    // adjustment so changing wheel direction never reverses shooter feedback.
    val currentRpm: Double
        get() {
            val sign = if (motorEncoder.direction == DcMotorSimple.Direction.REVERSE) -1.0 else 1.0
            return sign * motorEncoder.velocity * 60.0 / 28
        }

    var shooterPower
        get() = motor.power
        set(value) {
            motor.power = value
        }


    var turretPosition = 0.5
        get() = servo1.position
        set(value) {
            field = value.coerceIn(0.175, 0.850)
            servo1.position = field
            servo2.position = field
        }


    var turretAngle get() = -servoToDeg(turretPosition)
        set(value) {
            turretPosition = degToServo(value)
        }

    var fingerPosition
        get() = finger.position
        set(value) {
            finger.position = value
        }

    fun openFingerCommand() : Command = instant { openFinger() }
    fun closeFingerCommand() : Command = instant { closeFinger() }

    fun turretToPosition(pos : Double) : Command = instant { turretPosition = pos }

    fun openFinger() { fingerPosition = ShooterConfig.fingerOpen }
    fun closeFinger() { fingerPosition = ShooterConfig.fingerClose }

    fun turretGoToAngle(targetAngle: Double) { turretAngle = targetAngle }

    fun updateHeading(headingError : Double) {
        turretPosition += degToServo(headingError)
    }

    fun updateRpm(deltaTime : Duration) {
        val voltage = voltageSensor.voltage
        val pidPower = ShooterConfig.controllerRpm.calculate(currentRpm, targetRpm, deltaTime)

        var kS = ShooterConfig.kS
        if (targetRpm == 0.0) {
            kS = 0.0
        }
        val feedforwardPower = kS + ShooterConfig.kV * targetRpm
        motor.power = pidPower + feedforwardPower / voltage
    }

    fun shooterBusy(): Boolean {
        val busy = abs(targetRpm - currentRpm) > ShooterConfig.targetRpmTolerance
        return busy
    }

    fun waitForRpm() : Command = waitUntil { !shooterBusy() }

    fun goToRpm(rpm : Double) {
        targetRpm = rpm
    }

    fun goToRpmCommand(rpm: Double): Command =
        sequential(
            instant { goToRpm(rpm) },
            waitUntil { !shooterBusy() }
        )

    fun goToAutoRpmCommand(): Command =
        sequential(
            instant { goToRpm(autoRpm) },
            waitUntil { !shooterBusy() }
        )

    fun neededRpm(distance: Double) : Double {
        if (distance < 270) {
            autoRpm = (
                -0.0208476 * distance.pow(2) +
                        11.85304 * distance +
                        2053.49282
            ).coerceIn(0.0, 6000.0)
        }
        else {
            autoRpm = when (distance) {
                in 270.0 .. 305.0 -> 4100.0
                in 305.0 .. 325.0 -> 4200.0
                in 325.0 .. 335.0 -> 4300.0
                in 335.0 .. 365.0 -> 4600.0
                in 365.0 .. 380.0 -> 4800.0
                else -> 4900.0
            }
        }
        return autoRpm
    }

    fun startShooting() { shooterState = true }
    fun stopShooting() { shooterState = false }

    fun startShootingCommand() : Command = instant { startShooting() }
    fun stopShootingCommand() : Command = instant { stopShooting() }

}
