package org.firstinspires.ftc.teamcode.trajectoryes

import org.firstinspires.ftc.teamcode.collector.Collector
import org.firstinspires.ftc.teamcode.modules.actions.ActionLink
import org.firstinspires.ftc.teamcode.modules.actions.ActionsBuilder
import org.firstinspires.ftc.teamcode.modules.actions.ShootAction
import org.firstinspires.ftc.teamcode.modules.actions.WaitAction

fun rightBrickTrajectory(collector: Collector): ActionLink? {
    val builder = ActionsBuilder()
    val bus = collector.eventBus

    builder
        .next(WaitAction(3.0))
        .next(ShootAction(bus))

    return builder.build()
}