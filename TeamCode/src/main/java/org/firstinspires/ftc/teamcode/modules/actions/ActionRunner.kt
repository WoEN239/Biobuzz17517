package org.firstinspires.ftc.teamcode.modules.actions

import org.firstinspires.ftc.teamcode.collector.AutoMode
import org.firstinspires.ftc.teamcode.collector.Collector
import org.firstinspires.ftc.teamcode.collector.Settings
import org.firstinspires.ftc.teamcode.trajectoryes.rightBrickTrajectory
import org.firstinspires.ftc.teamcode.trajectoryes.rightNonBrickTrajectory

fun attachActionRunner(collector: Collector) {
    var currentAction: ActionLink? = if (Settings.autoMode == AutoMode.NON_BRICK)
            rightNonBrickTrajectory(collector)
        else
            rightBrickTrajectory(collector)

    collector.startEvent += {
        currentAction?.action?.start()
    }

    collector.updateEvent += {
        if (currentAction != null) {
            currentAction!!.action.update()

            if (currentAction!!.action.isEnd()) {
                currentAction!!.action.stop(false)
                currentAction = currentAction!!.nextAction
                currentAction?.action?.start()
            }
        }
    }

    collector.stopEvent += {
        currentAction?.action?.stop(true)
    }
}