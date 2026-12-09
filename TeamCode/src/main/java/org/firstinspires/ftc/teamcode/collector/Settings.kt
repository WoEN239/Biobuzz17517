package org.firstinspires.ftc.teamcode.collector

import com.acmerobotics.dashboard.config.Config
import org.firstinspires.ftc.teamcode.utils.units.Pos

enum class StartOrientation {
    LEFT,
    RIGHT
}

enum class AutoMode{
    BRICK,
    NON_BRICK
}

object Settings {
    var orientation = StartOrientation.LEFT
    var autoMode = AutoMode.NON_BRICK
}