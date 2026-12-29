package org.firstinspires.ftc.teamcode.modules

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.collector.Collector
import org.firstinspires.ftc.teamcode.modules.utils.IGamepadListener

@Config
internal object EMERGENCY_STOP_CONFIG {
    @JvmField
    var TIMER = 2.0 * 60.0 - 2.0
}

fun attachEmergencyStop(collector: Collector) {
    val gameTimer = ElapsedTime()

    collector.startEvent += {
        gameTimer.reset()
    }

    collector.gamepad.addGamepad2Listener(object: IGamepadListener {
        override fun update(gamepadData: Gamepad) {
            if(gamepadData.left_bumper && gamepadData.right_bumper && gameTimer.seconds() > EMERGENCY_STOP_CONFIG.TIMER)
                OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().activity).stopActiveOpMode()
        }
    })
}