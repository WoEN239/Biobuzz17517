package org.firstinspires.ftc.teamcode.modules.driveTrain

import androidx.core.math.MathUtils.clamp
import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.collector.Collector
import org.firstinspires.ftc.teamcode.collector.RunMode
import org.firstinspires.ftc.teamcode.modules.transfer.GetShuttingConsumer
import org.firstinspires.ftc.teamcode.modules.utils.IGamepadListener
import org.firstinspires.ftc.teamcode.utils.Reg
import org.firstinspires.ftc.teamcode.utils.RegParams
import org.firstinspires.ftc.teamcode.utils.motor.MotorOnly
import org.firstinspires.ftc.teamcode.utils.units.Vec
import kotlin.math.PI
import kotlin.math.absoluteValue
import kotlin.math.max

@Config
internal object DRIVE_TRAIN_CONFIG {
    @JvmField
    var X_REGULATOR = RegParams(kF = 6.9, kP = 5.0)

    @JvmField
    var Y_REGULATOR = RegParams(kF = 7.7, kP = 6.0)

    @JvmField
    var H_REGULATOR = RegParams(kF = 1.2, kP = 1.2)

    @JvmField
    var MAX_ROBOT_LINEAR_VELOCITY = 2.3

    @JvmField
    var MAX_ROBOT_ANGULAR_VELOCITY = 10.2

    @JvmField
    var W = 0.8

    @JvmField
    var SHUTTING_DRIVE_SPEED = 0.3
}

class SetDriveVelEvent(val linearVel: Vec, val angularVel: Double)

fun attachDriveTrain(collector: Collector) {
    val leftForwardMotor = MotorOnly(
        collector.hardwareMap
            .get("leftForwardMotor") as DcMotorEx
    )
    val leftBackMotor = MotorOnly(
        collector.hardwareMap
            .get("leftBackMotor") as DcMotorEx
    )
    val rightForwardMotor = MotorOnly(
        collector.hardwareMap
            .get("rightForwardMotor") as DcMotorEx
    )
    val rightBackMotor = MotorOnly(
        collector.hardwareMap
            .get("rightBackMotor") as DcMotorEx
    )

    leftForwardMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
    leftBackMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
    rightForwardMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
    rightBackMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE

    leftBackMotor.direction = DcMotorSimple.Direction.REVERSE
    rightBackMotor.direction = DcMotorSimple.Direction.REVERSE

    val odometryConsumer = collector.eventBus(GetOdometryConsumerEvent()).consumer

    var linearPower = Vec.ZERO
    var angularPower = 0.0

    var targetLinearVelocity = Vec.ZERO
    var targetAngularVelocity = 0.0

    var shuttingConsumer: () -> Boolean = { false }

    val xRegulator = Reg(DRIVE_TRAIN_CONFIG.X_REGULATOR)
    val yRegulator = Reg(DRIVE_TRAIN_CONFIG.Y_REGULATOR)
    val hRegulator = Reg(DRIVE_TRAIN_CONFIG.H_REGULATOR)

    collector.eventBus.sub(SetDriveVelEvent::class) {
        targetLinearVelocity = it.linearVel
        targetAngularVelocity = it.angularVel
    }

    collector.gamepad.addGamepad1Listener(object : IGamepadListener {
        override fun update(gamepadData: Gamepad) {
            val pos = odometryConsumer().pos

            linearPower =
                Vec(
                    -gamepadData.left_stick_y.toDouble(),
                    -gamepadData.left_stick_x.toDouble()
                )
                    .turn(
                        -pos.angle() + PI / 2.0
                    )
            angularPower = -gamepadData.right_stick_x.toDouble()

            fun calculate(x: Double) =
                (1 - DRIVE_TRAIN_CONFIG.W) * x + DRIVE_TRAIN_CONFIG.W * x * x * x

            linearPower = Vec(calculate(linearPower.x), calculate(linearPower.y))
            angularPower = calculate(angularPower)

            if (shuttingConsumer.invoke()) {
                linearPower *= DRIVE_TRAIN_CONFIG.SHUTTING_DRIVE_SPEED
                angularPower *= DRIVE_TRAIN_CONFIG.SHUTTING_DRIVE_SPEED
            }

            targetLinearVelocity = linearPower * DRIVE_TRAIN_CONFIG.MAX_ROBOT_LINEAR_VELOCITY
            targetAngularVelocity = angularPower * DRIVE_TRAIN_CONFIG.MAX_ROBOT_ANGULAR_VELOCITY
        }
    })

    fun setPowers(
        leftForwardPower: Double,
        leftBackPower: Double,
        rightForwardPower: Double,
        rightBackPower: Double
    ) {
        var leftForwardPower = leftForwardPower
        var leftBackPower = leftBackPower
        var rightForwardPower = rightForwardPower
        var rightBackPower = rightBackPower

        var absoluteMaximum = leftForwardPower.absoluteValue

        if (absoluteMaximum < leftBackPower.absoluteValue)
            absoluteMaximum = leftBackPower.absoluteValue

        if (absoluteMaximum < rightForwardPower.absoluteValue)
            absoluteMaximum = rightForwardPower.absoluteValue

        if (absoluteMaximum < rightBackPower.absoluteValue)
            absoluteMaximum = rightBackPower.absoluteValue

        if (absoluteMaximum > 1.0) {
            leftForwardPower /= absoluteMaximum
            leftBackPower /= absoluteMaximum
            rightForwardPower /= absoluteMaximum
            rightBackPower /= absoluteMaximum
        }

        leftForwardMotor.power = leftForwardPower
        leftBackMotor.power = leftBackPower
        rightForwardMotor.power = rightForwardPower
        rightBackMotor.power = rightBackPower
    }

    collector.startEvent += {
        xRegulator.start()
        yRegulator.start()
        hRegulator.start()

        shuttingConsumer = collector.eventBus.invoke(GetShuttingConsumer()).consumer
    }

    collector.updateEvent +=
//        if (collector.runMode == RunMode.MANUAL) {
//            {
//                setPowers(
//                    linearPower.x - linearPower.y - angularPower,
//                    linearPower.x + linearPower.y - angularPower,
//                    linearPower.x + linearPower.y + angularPower,
//                    linearPower.x - linearPower.y + angularPower
//                )
//            }
//        } else {
        {
            val odometry = odometryConsumer()

            val velocityErr = targetLinearVelocity - odometry.linearVel

            collector.telemetry.addData("target robot vel x", targetLinearVelocity.x)
            collector.telemetry.addData("target robot vel y", targetLinearVelocity.y)
            collector.telemetry.addData("target robot angular vel", targetAngularVelocity)

            linearPower = Vec(
                xRegulator.update(
                    velocityErr.x,
                    targetLinearVelocity.x,
                    collector.battery.currentVoltage
                ),
                yRegulator.update(
                    velocityErr.y,
                    targetLinearVelocity.y,
                    collector.battery.currentVoltage
                )
            )

            if(collector.runMode == RunMode.MANUAL) {
                val absMax = max(linearPower.x.absoluteValue, linearPower.y.absoluteValue)

                if (absMax > collector.battery.currentVoltage)
                    linearPower = Vec(
                        linearPower.x / absMax * collector.battery.currentVoltage,
                        linearPower.y / absMax * collector.battery.currentVoltage
                    )
            }

            var angularPower =
                hRegulator.update(
                    targetAngularVelocity - odometry.angularVel,
                    targetAngularVelocity,
                    collector.battery.currentVoltage
                )

            if(collector.runMode == RunMode.MANUAL)
                angularPower = clamp(angularPower, -collector.battery.currentVoltage, collector.battery.currentVoltage)

            setPowers(
                collector.battery.voltageToPower(linearPower.x - linearPower.y - angularPower),
                collector.battery.voltageToPower(linearPower.x + linearPower.y - angularPower),
                collector.battery.voltageToPower(linearPower.x + linearPower.y + angularPower),
                collector.battery.voltageToPower(linearPower.x - linearPower.y + angularPower)
            )
        }
//        }
}