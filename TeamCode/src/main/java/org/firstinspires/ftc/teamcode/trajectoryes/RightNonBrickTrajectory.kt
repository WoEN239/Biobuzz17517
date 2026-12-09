package org.firstinspires.ftc.teamcode.trajectoryes

import org.firstinspires.ftc.teamcode.collector.Collector
import org.firstinspires.ftc.teamcode.modules.actions.ActionLink
import org.firstinspires.ftc.teamcode.modules.actions.ActionsBuilder
import org.firstinspires.ftc.teamcode.modules.actions.DriveAction
import org.firstinspires.ftc.teamcode.modules.actions.FlowerDownAction
import org.firstinspires.ftc.teamcode.modules.actions.FlowerShootAction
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

fun rightNonBrickTrajectory(collector: Collector): ActionLink? {
    val bus = collector.eventBus

    val builder = ActionsBuilder()

    builder.next(WaitAction(3.2))
        .next(ShootAction(bus))
        .next(DriveAction(bus, DriveSegment(Pos(Vec(1.466, -1.126), Ang.ofDeg(-47.0)))))
        .next(StartEatAction(bus))
        .next(DriveAction(bus, DriveSegment(Pos(Vec(1.546, -1.757), Ang.ofDeg(0.0)), linearVelConstrain = 1.0, angularVelConstrain = 1.0)))
        .next(WaitAction(1.0))
        .next(StopEatAction(bus))
        .next(DriveAction(bus, DriveSegment(Pos(Vec(-1.198, -0.65), Ang.ofDeg(-180.0))), DriveSegment(Pos(Vec(-1.198, -0.54), Ang.ofDeg(-180.0)))))
        .next(WaitAction(0.5))
        .next(ShootAction(bus))
        .next(StartEatAction(bus))
        .next(FlowerDownAction(bus))
        .next(WaitAction(0.2))
        .next(DriveAction(bus, DriveSegment(Pos(Vec(-1.678, -0.54), Ang.ofDeg(-180.0)), positionWindow = 1.0)))
        .next(FlowerShootAction(bus))
        .next(DriveAction(bus, MoveSegment(Vec(-0.803, -0.903)), MoveSegment(Vec(0.583, -0.903))))
        .next(StartEatAction(bus))
        .next(DriveAction(bus, DriveSegment(Pos(0.545, -1.559, -PI / 2.0), linearVelConstrain = 1.0)))
        .next(WaitAction(2.0))
        .next(StopEatAction(bus))
        .next(DriveAction(bus, MoveSegment(Vec(1.380, -0.309))))
        .next(ShootAction(bus))
        .next(DriveAction(bus, DriveSegment(Pos(-0.972, -0.340, 0.0)), DriveSegment(Pos(-1.276, -1.491, PI / 2.0))))

    return builder.build()
}