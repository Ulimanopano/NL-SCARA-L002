#pragma once
#include "../core/toolpath_types.h"
#include "../../motion/path_planner.h"

/** Convierte los movimientos de un plan en los puntos que se exportan a G-code. */
inline ToolPath toToolPath(const scara::Plan& plan) {
    ToolPath toolpath;
    for (const scara::PlanPoint& planned : plan.points) {
        // La posición de partida y las muestras de dibujo no generan movimiento
        if (planned.type == scara::MoveType::Start || !planned.send) continue;

        ToolPathPoint point(planned.p.x, planned.p.y, planned.q.z);
        point.theta1 = planned.q.j1;
        point.theta2 = planned.q.j2;
        point.feedrate = planned.feed;
        point.is_cutting = planned.laser;
        point.laser_power = planned.power;
        point.move_xy = planned.move_xy;
        point.move_z = planned.move_z;
        toolpath.add_point(point);
    }
    return toolpath;
}
