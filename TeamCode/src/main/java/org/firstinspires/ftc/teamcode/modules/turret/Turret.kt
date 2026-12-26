package org.firstinspires.ftc.teamcode.modules.turret

import androidx.core.math.MathUtils.clamp
import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.collector.Collector
import org.firstinspires.ftc.teamcode.collector.RunMode
import org.firstinspires.ftc.teamcode.modules.driveTrain.GetOdometryConsumerEvent
import org.firstinspires.ftc.teamcode.modules.utils.GamepadListener
import org.firstinspires.ftc.teamcode.utils.motor.CachedMotor
import org.firstinspires.ftc.teamcode.utils.motor.CachedServo
import org.firstinspires.ftc.teamcode.utils.units.Ang
import org.firstinspires.ftc.teamcode.utils.units.Color
import org.firstinspires.ftc.teamcode.utils.units.Vec
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.absoluteValue
import kotlin.math.max
import kotlin.math.min
import kotlin.math.tan

data class TurretRegulatorParams(
    @JvmField var p: Double,
    @JvmField var i: Double,
    @JvmField var d: Double,
    @JvmField var f: Double
) {
    override fun equals(other: Any?): Boolean {
        if (other == null)
            return false

        if (other !is TurretRegulatorParams)
            return false

        if (abs(other.p - p) < 0.00001 && abs(other.i - i) < 0.00001 && abs(other.d - d) < 0.00001 && abs(
                other.f - f
            ) < 0.00001
        )
            return true

        return false
    }

    override fun hashCode(): Int {
        var result = p.hashCode()
        result = 31 * result + i.hashCode()
        result = 31 * result + d.hashCode()
        result = 31 * result + f.hashCode()
        return result
    }

    override fun toString(): String {
        return "($p, $i, $d, $f)"
    }
}

@Config
internal object TURRET_CONFIG {
    @JvmField
    var REGULATOR = TurretRegulatorParams(250.0, 0.0, 0.0, 12.4)

    @JvmField
    var PULLEY_VELOCITY = 0.0

    @JvmField
    var TURRET_ANGLE = 0.5

    @JvmField
    var CENTER_POS = -0.02067

    @JvmField
    var MIN_ROTATE = Ang.ofDeg(-90.0)

    @JvmField
    var MAX_ROTATE = Ang.ofDeg(90.0)

    @JvmField
    var ROTATE_SERVO_MAX_ANGLE = PI * 1.5

    @JvmField
    var ROTATE_SERVO_MAGIC_K = 1.05

    @JvmField
    var SHOOT_POINT = Vec(/*11.0 * 2.54 / 100.0*/ 0.25, -12.0 * 2.54 / 100.0 - 0.05)

    @JvmField
    var SERVO_MIN_ANGLE = 0.55

    @JvmField
    var SERVO_MAX_ANGLE = 0.96

    @JvmField
    var PULLEY_AT_TARGET_SENS = 100.0

    @JvmField
    var TURRET_POINTS = arrayListOf(
//        TurretPoint(1.916, 1530.0, 0.96,)
        TurretPoint(0.79, 1500.0, 0.68, 2.13 - 1.66),
        TurretPoint(1.488, 1560.0, 0.92, 3.94 - 3.24),
        TurretPoint(2.33, 1820.0, 0.96, 2.85 - 1.88),
//        TurretPoint(1.45, 1420.0, 0.88, 1.0),
//        TurretPoint(2.22, 1620.0, 0.96, 1.0)
    )

    @JvmField
    var PULLEY_VELOCITY_COMPENSATE_K = 1.0

    @JvmField
    var HEADING_ANGULAR_VELOCITY_COMPENSATE_K = 0.12//0.12

    @JvmField
    var HEADING_FEED_FORWARD = 0.0//10.0

    @JvmField
    var HIVE_FACE_POINT = Vec(0.475, -0.34)

    @JvmField
    var HIVE_FACE_OFFSET = 0.17

    @JvmField
    var OFFSET_ALPHA = 0.6235987755982988

    @JvmField
    var FEED_FORWARD_SENS = 0.01

    @JvmField
    var SHUTTING_CALCULATE_STEPS = 2

    @JvmField
    var SHUTTING_THRESHOLD = 80.0

    @JvmField
    var SHUTTING_UP_POWER = 1.0
}

class TurretPoint(
    @JvmField val l: Double,
    @JvmField val velocity: Double,
    @JvmField val angle: Double,
    @JvmField val time: Double
)

class GetTurretAtTargetConsumer(var consumer: () -> Boolean = { false })

fun attachTurret(collector: Collector) {
    val motor = CachedMotor(collector.hardwareMap.get("turretMotor") as DcMotorEx)

    val turretAngleServo = CachedServo(collector.hardwareMap.get("turretAngleServo") as Servo)

    motor.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
    motor.mode = DcMotor.RunMode.RUN_USING_ENCODER
    motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE

    val rawTurretRotateServo = collector.hardwareMap.get("turretRotateServo") as ServoImplEx

    rawTurretRotateServo.pwmRange = PwmControl.PwmRange(500.0, 2500.0)

    val turretRotateServo = CachedServo(rawTurretRotateServo)
    turretRotateServo.direction = Servo.Direction.REVERSE

    val odometryConsumer = collector.eventBus(GetOdometryConsumerEvent()).consumer

    var turretAtTarget = false
    var turretOldRotate: Ang? = null

    val deltaTime = ElapsedTime()

    collector.eventBus.sub(GetTurretAtTargetConsumer::class) {
        it.consumer = { turretAtTarget }
    }

    motor.setVelocityPIDFCoefficients(
        TURRET_CONFIG.REGULATOR.p,
        TURRET_CONFIG.REGULATOR.i,
        TURRET_CONFIG.REGULATOR.d,
        TURRET_CONFIG.REGULATOR.f
    )

    var shootOffsetLeft = Vec.ZERO
    var shootOffsetRight = Vec.ZERO

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.dpadLeftWasPressed() }, {
        shootOffsetLeft += Vec(-3.0 * 2.54 / 100.0, 0.0)
    }))

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.dpadRightWasPressed() }, {
        shootOffsetLeft += Vec(3.0 * 2.54 / 100.0, 0.0)
    }))

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.dpadUpWasPressed() }, {
        shootOffsetLeft += Vec(0.0, 3.0 * 2.54 / 100.0)
    }))

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.dpadDownWasPressed() }, {
        shootOffsetLeft += Vec(0.0, -3.0 * 2.54 / 100.0)
    }))

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.circleWasPressed() }, {
        shootOffsetRight += Vec(3.0 * 2.54 / 100.0, 0.0)
    }))

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.squareWasPressed() }, {
        shootOffsetRight += Vec(-3.0 * 2.54 / 100.0, 0.0)
    }))

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.triangleWasPressed() }, {
        shootOffsetRight += Vec(0.0, 3.0 * 2.54 / 100.0)
    }))

    collector.gamepad.addGamepad2Listener(GamepadListener({ it.crossWasPressed() }, {
        shootOffsetRight += Vec(0.0, -3.0 * 2.54 / 100.0)
    }))

    collector.gamepad.addGamepad1Listener(GamepadListener({ it.dpadLeftWasReleased() }, {
        shootOffsetLeft = Vec.ZERO
        shootOffsetRight = Vec.ZERO
    }))

    collector.startEvent += {
        deltaTime.reset()
    }

    collector.updateEvent += {
//        motor.setVelocityPIDFCoefficients(
//            TURRET_CONFIG.REGULATOR.p,
//            TURRET_CONFIG.REGULATOR.i,
//            TURRET_CONFIG.REGULATOR.d,
//            TURRET_CONFIG.REGULATOR.f
//        )
//
//        motor.velocity = TURRET_CONFIG.PULLEY_VELOCITY
//
//        turretAngleServo.position = clamp(
//            TURRET_CONFIG.TURRET_ANGLE, TURRET_CONFIG.SERVO_MIN_ANGLE,
//            TURRET_CONFIG.SERVO_MAX_ANGLE
//        )

        val dt = deltaTime.seconds()
        deltaTime.reset()

        val odometry = odometryConsumer()

        val turretPoint = odometry.pos.vec + Vec(TURRET_CONFIG.CENTER_POS, 0.0)
            .turn(odometry.pos.angle.angle)

        val shootGamepadOffset = if (turretPoint.x < 0.0) shootOffsetLeft else shootOffsetRight
        val shootSideMultiplier = Vec(if (turretPoint.x > 0.0) 1.0 else -1.0, 1.0)

        val aimPoint = TURRET_CONFIG.SHOOT_POINT * shootSideMultiplier + shootGamepadOffset

        val hiveFaceOffset = Vec(
            0.0, if (turretPoint.y > aimPoint.y)
                TURRET_CONFIG.HIVE_FACE_OFFSET else -TURRET_CONFIG.HIVE_FACE_OFFSET
        )

        val hiveFaceCenter =
            TURRET_CONFIG.HIVE_FACE_POINT * shootSideMultiplier + shootGamepadOffset

        val hiveFacePoint = hiveFaceCenter + hiveFaceOffset

        collector.telemetry.drawCircle(aimPoint, 0.05, Color.RED)
        collector.telemetry.drawCircle(hiveFacePoint, 0.05, Color.BLACK)

        val robotInNonShootingArea =
            turretPoint.x in -TURRET_CONFIG.HIVE_FACE_POINT.x + shootGamepadOffset.x..TURRET_CONFIG.HIVE_FACE_POINT.x + shootGamepadOffset.x

        val robotCalcPoint =
            if (robotInNonShootingArea) Vec(hiveFacePoint.x, turretPoint.y) else turretPoint

        val alpha =
            (Ang((robotCalcPoint - hiveFacePoint).rot()) - Ang((robotCalcPoint - aimPoint).rot())) *
                    (if (robotCalcPoint.y > aimPoint.y) 1.0 else -1.0) * -shootSideMultiplier.x

        val shootPoint = (if (alpha.angle > 0.0) {
            { aimPoint }
        } else {
            {
                fun getIntersection(p1: Vec, p2: Vec, p3: Vec, p4: Vec): Vec {
                    var delta = (p2.x - p1.x) * (p4.y - p3.y) - (p2.y - p1.y) * (p4.x - p3.x)

                    if (delta.absoluteValue < 0.0001)
                        delta += 0.0001

                    val t = ((p3.x - p1.x) * (p4.y - p3.y) - (p3.y - p1.y) * (p4.x - p3.x)) / delta

                    return Vec(p1.x + t * (p2.x - p1.x), p1.y + t * (p2.y - p1.y))
                }

                val a =
                    PI / 2.0 - TURRET_CONFIG.OFFSET_ALPHA * if (robotCalcPoint.y > aimPoint.y) 1.0 else -1.0

                val k = tan(PI / 2.0 + if (robotCalcPoint.x > 0.0) a else -a)
                val b = aimPoint.y - aimPoint.x * k

                val p2 = Vec(hiveFaceCenter.x, k * hiveFaceCenter.x + b)

                collector.telemetry.drawCircle(p2, 0.05, Color.BLUE)

                val p = getIntersection(p2, aimPoint, robotCalcPoint, hiveFacePoint)

                Vec(
                    clamp(p.x, min(p2.x, aimPoint.x), max(p2.x, aimPoint.x)),
                    clamp(p.y, min(aimPoint.y, p2.y), max(aimPoint.y, p2.y))
                )
            }
        })()

        collector.telemetry.drawCircle(robotCalcPoint, 0.05, Color.YELLOW)
        collector.telemetry.drawCircle(shootPoint, 0.05, Color.GREEN)

        val globalRobotVelocity = odometry.linearVel.turn(odometry.pos.angle())

        fun calcPont(l: Double): TurretPoint {
            val points = TURRET_CONFIG.TURRET_POINTS

            var firstIndex = 0

            for (i in 1..<points.size - 1) {
                if (points[i].l > l)
                    break

                firstIndex = i
            }

            val min = points[firstIndex]
            val max = points[firstIndex + 1]

            val k = (l - min.l) / (max.l - min.l)

            return TurretPoint(
                l,
                min.velocity + (max.velocity - min.velocity) * k,
                min.angle + (max.angle - min.angle) * k,
                min.time + (max.time - min.time)
            )
        }

        val targetPulleyVelocity: Double
        val targetTurretAngle: Double

        fun dreamCalc(calcShootPoint: Vec): Vec {
            val l = clamp(
                (calcShootPoint - robotCalcPoint).l(),
                TURRET_CONFIG.TURRET_POINTS.first().l,
                TURRET_CONFIG.TURRET_POINTS.last().l
            )

            val dream = calcPont(l)

            return globalRobotVelocity * -TURRET_CONFIG.PULLEY_VELOCITY_COMPENSATE_K * dream.time + shootPoint
        }

        var point = dreamCalc(shootPoint)

        repeat(TURRET_CONFIG.SHUTTING_CALCULATE_STEPS) {
            point = dreamCalc(point)
        }

        val pulleyErr = point - robotCalcPoint

        val rawL = pulleyErr.l()

        val calc = calcPont(
            clamp(
                rawL,
                TURRET_CONFIG.TURRET_POINTS.first().l,
                TURRET_CONFIG.TURRET_POINTS.last().l
            )
        )

        targetPulleyVelocity = calc.velocity
        targetTurretAngle = calc.angle

//        targetPulleyVelocity = TURRET_CONFIG.PULLEY_VELOCITY
//        targetTurretAngle = clamp(
//            TURRET_CONFIG.TURRET_ANGLE, TURRET_CONFIG.SERVO_MIN_ANGLE,
//            TURRET_CONFIG.SERVO_MAX_ANGLE
//        )

        turretAngleServo.position = clamp(
            targetTurretAngle,
            TURRET_CONFIG.SERVO_MIN_ANGLE,
            TURRET_CONFIG.SERVO_MAX_ANGLE
        )

        val motorVelocity = motor.velocity

//        if (targetPulleyVelocity - motorVelocity > TURRET_CONFIG.SHUTTING_THRESHOLD)
//            motor.power = TURRET_CONFIG.SHUTTING_UP_POWER
//        else if(motorVelocity - targetPulleyVelocity > TURRET_CONFIG.SHUTTING_THRESHOLD)
//            motor.power = -TURRET_CONFIG.SHUTTING_UP_POWER
//        else
            motor.velocity = targetPulleyVelocity

        turretAtTarget =
            (motor.velocity - targetPulleyVelocity).absoluteValue < TURRET_CONFIG.PULLEY_AT_TARGET_SENS

        val turretRotate = Ang(pulleyErr.rot())

        turretRotateServo.position = clamp(
            (turretRotate - odometry.pos.angle + PI).angle +
                    (if (odometry.angularVel.absoluteValue > TURRET_CONFIG.FEED_FORWARD_SENS && collector.runMode == RunMode.AUTO)
                        -odometry.angularVel * TURRET_CONFIG.HEADING_ANGULAR_VELOCITY_COMPENSATE_K
                    else 0.0) +
                    (if (turretOldRotate != null && (turretRotate - turretOldRotate!!).toDouble().absoluteValue > TURRET_CONFIG.FEED_FORWARD_SENS)
                        (turretRotate - turretOldRotate!!).angle * TURRET_CONFIG.HEADING_FEED_FORWARD * dt else 0.0),
            TURRET_CONFIG.MIN_ROTATE.angle, TURRET_CONFIG.MAX_ROTATE.angle
        ) * TURRET_CONFIG.ROTATE_SERVO_MAGIC_K / TURRET_CONFIG.ROTATE_SERVO_MAX_ANGLE + (1.0 - 0.512)

        turretOldRotate = turretRotate

        collector.telemetry.addData("raw turret l", rawL)
        collector.telemetry.addData("target pulley velocity", targetPulleyVelocity)
        collector.telemetry.addData("pulley velocity", motorVelocity)
    }
}