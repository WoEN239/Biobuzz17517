package org.firstinspires.ftc.teamcode.trajectoryes

import org.firstinspires.ftc.teamcode.collector.Collector
import org.firstinspires.ftc.teamcode.modules.actions.ActionLink
import org.firstinspires.ftc.teamcode.modules.actions.ActionsBuilder
import org.firstinspires.ftc.teamcode.modules.actions.DriveAction
import org.firstinspires.ftc.teamcode.modules.actions.FlowerDownAction
import org.firstinspires.ftc.teamcode.modules.actions.FlowerShootAction
import org.firstinspires.ftc.teamcode.modules.actions.FlowerUpAction
import org.firstinspires.ftc.teamcode.modules.actions.ShootAction
import org.firstinspires.ftc.teamcode.modules.actions.StartEatAction
import org.firstinspires.ftc.teamcode.modules.actions.StopEatAction
import org.firstinspires.ftc.teamcode.modules.actions.WaitAction
import org.firstinspires.ftc.teamcode.modules.driveTrain.DriveSegment
import org.firstinspires.ftc.teamcode.modules.driveTrain.MoveSegment
import org.firstinspires.ftc.teamcode.utils.units.Ang
import org.firstinspires.ftc.teamcode.utils.units.Pos
import org.firstinspires.ftc.teamcode.utils.units.Vec
import kotlin.math.PI

fun rightBrickTrajectory(collector: Collector): ActionLink? {
    val builder = ActionsBuilder()
    val bus = collector.eventBus


    builder.next(WaitAction(3.35))
        .next(ShootAction(bus))
        .next(WaitAction(0.1))
//        .next(DriveAction(bus, DriveSegment(Pos(Vec(1.466, -1.126), Ang.ofDeg(-47.0)))))
        .next(StartEatAction(bus))
        .next(DriveAction(bus,DriveSegment(Pos(1.626, -1.7, -PI / 2.0), linearVelConstrain = 0.4 )))
//        .next(
//            DriveAction(
//                bus,
//                DriveSegment(
//                    Pos(Vec(1.546, -1.757), Ang.ofDeg(0.0)),
//                    linearVelConstrain = 1.0,
//                    angularVelConstrain = 1.0
//                )
//            )
//        )
        .next(WaitAction(0.8))
        .next(StopEatAction(bus))
        .next(
            DriveAction(
                bus, DriveSegment(Pos(Vec(-1.0, -0.7), Ang.ofDeg(-180.0)), positionWindow = 0.5),
                MoveSegment((Vec(-1.258, -0.6)))
            )
        )
        .next(WaitAction(0.5))
        .next(FlowerDownAction(bus))
        .next(ShootAction(bus))
        .next(StartEatAction(bus))
        .next(
            DriveAction(
                bus,
                MoveSegment(Vec(-1.678, -0.6), positionWindow = 1.0)
            )
        )
        .next(FlowerShootAction(bus))
        .next(DriveAction(bus, MoveSegment(Vec(-0.803, -0.903)), DriveSegment(Pos(0.5, -0.903, -PI / 2.0))))
        .next(StartEatAction(bus))
        .next(WaitAction(0.1))
        .next(DriveAction(bus, MoveSegment(Vec(0.55, -1.559))))
        .next(WaitAction(1.9))
        .next(StopEatAction(bus))
        .next(DriveAction(bus, MoveSegment(Vec(1.428, -0.918))))
        .next(WaitAction(0.3))
        .next(ShootAction(bus))
        .next(FlowerUpAction(bus))
        .next(StartEatAction(bus))
        .next(DriveAction(bus, DriveSegment(Pos(0.260, -1.626, PI), positionWindow = 0.5),
            MoveSegment(Vec(-0.215, -1.623), positionWindow = 0.5)))
        .next(WaitAction(0.2))
        .next(DriveAction(bus, DriveSegment(Pos(1.450, -0.4, 0.0))))
        .next(StopEatAction(bus))
        .next(WaitAction(0.2))
        .next(ShootAction(bus))
        .next(
            DriveAction(
                bus,
                DriveSegment(Pos(-0.972, -0.25, 0.0), positionWindow = 0.5),
                DriveSegment(Pos(-1.276, -1.55, PI / 2.0))
            )
        )

    return builder.build()
}