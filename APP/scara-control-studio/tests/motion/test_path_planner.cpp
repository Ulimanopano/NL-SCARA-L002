// Cinemática con límites y planificador de trayectorias (sin Qt)
#include "motion/path_planner.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace scara;

static int failures = 0;
#define CHECK(condition)                                                     \
    do {                                                                     \
        if (!(condition)) {                                                  \
            std::printf("FALLA línea %d: %s\n", __LINE__, #condition);       \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

static bool same(const JointPos& a, const JointPos& b, double tolerance = 1e-6) {
    return std::abs(a.j1 - b.j1) < tolerance && std::abs(a.j2 - b.j2) < tolerance &&
           std::abs(a.z - b.z) < tolerance;
}

static double distanceToSegment(const CartPos& p, const Point2& a, const Point2& b) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double u = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy),
                                0.0, 1.0);
    return std::hypot(p.x - a.x - u * dx, p.y - a.y - u * dy);
}

// Reglas que debe cumplir cualquier plan
static void checkPlan(const ScaraKinematics& kinematics, const Plan& plan, double tool_speed) {
    const RobotSpec& spec = kinematics.spec();
    CHECK(plan.ok());
    for (std::size_t i = 1; i < plan.points.size(); ++i) {
        const PlanPoint& a = plan.points[i - 1];
        const PlanPoint& b = plan.points[i];
        const double minutes = (b.t - a.t) / 60.0;
        CHECK(minutes > 0.0);
        CHECK(kinematics.checkLimits(b.q).empty());
        CHECK(std::abs(b.q.j1 - a.q.j1) / minutes <= spec.j1.max_velocity * 1.000001);
        CHECK(std::abs(b.q.j2 - a.q.j2) / minutes <= spec.j2.max_velocity * 1.000001);
        CHECK(std::abs(b.q.z - a.q.z) / minutes <= spec.z.max_velocity * 1.000001);
        CHECK(b.feed > 0.0);
        if (b.type == MoveType::Linear) {
            const double length = std::hypot(b.p.x - a.p.x, b.p.y - a.p.y, b.p.z - a.p.z);
            CHECK(length <= spec.segment_mm + 1e-6);
            CHECK(length / minutes <= tool_speed * 1.000001);
            CHECK(std::abs(jointFeed(a.q, b.q, b.t - a.t) - b.feed) < 1e-6);
        } else {
            CHECK(!b.laser);  // el láser solo va encendido en rectas
        }
    }
}

int main() {
    RobotSpec spec;
    CHECK(spec.validate().empty());
    RobotSpec broken = spec;
    broken.home.j1 = 500.0;
    CHECK(!broken.validate().empty());

    const ScaraKinematics kinematics(spec);

    // --- IK(FK(q)) recupera q en todo el rango articular ---
    int lost = 0;
    for (double j1 = spec.j1.min; j1 <= spec.j1.max; j1 += 4.5) {
        for (double j2 = spec.j2.min; j2 <= spec.j2.max; j2 += 4.85) {
            const JointPos q{j1, j2, 50.0};
            const IkResult ik = kinematics.inverse(kinematics.forward(q));
            bool found = false;
            for (const auto& candidate : ik.candidates) {
                found = found || same(candidate.q, q, 1e-3);
                CHECK(kinematics.checkLimits(candidate.q).empty());
            }
            if (!found) ++lost;
        }
    }
    CHECK(lost == 0);

    // Extremos exactos de los límites y brazo totalmente extendido
    for (const JointPos q : {JointPos{0, 0, 0}, JointPos{171, 291, 170}, JointPos{0, 291, 0},
                             JointPos{171, 0, 0}, JointPos{90, 145.5, 50}, JointPos{37, 145.5, 3}}) {
        const IkResult ik = kinematics.inverse(kinematics.forward(q));
        CHECK(!ik.candidates.empty());
    }

    CHECK(kinematics.inverse({500, 0, 10}).candidates.empty());
    CHECK(kinematics.inverse({500, 0, 10}).error.find("alcance") != std::string::npos);
    // Alcanzable por longitud pero detrás del robot
    const IkResult behind = kinematics.inverse({0, -300, 10});
    CHECK(behind.candidates.empty() && behind.error.find("límites") != std::string::npos);
    CHECK(kinematics.inverse({0, 300, 200}).candidates.empty());  // Z fuera
    CHECK(kinematics.elbowOf({90, 200, 0}) == Elbow::Positive);
    CHECK(kinematics.elbowOf({90, 100, 0}) == Elbow::Negative);
    CHECK(kinematics.elbowOf({90, 145.5, 0}) == Elbow::Straight);

    const PathPlanner planner(spec);

    // --- Trabajo: cuadrado de 40 mm, empezando en home ---
    const CartPos center = kinematics.forward({60, 200, spec.work_z_mm});
    Stroke square;
    square.points = {{center.x - 20, center.y - 20}, {center.x + 20, center.y - 20},
                     {center.x + 20, center.y + 20}, {center.x - 20, center.y + 20}};
    square.power = {40, 50, 60, 70};
    square.closed = true;

    const double speed = 1000.0;
    const Plan job = planner.planJob({square}, speed, spec.home);
    if (!job.ok()) std::printf("error: %s\n", job.error.c_str());
    checkPlan(kinematics, job, speed);

    if (job.ok()) {
        // Colocación: primer movimiento solo en J1/J2 (conserva la altura)
        CHECK(same(job.points.front().q, spec.home));
        CHECK(job.points[1].type == MoveType::Rapid && job.points[1].move_xy &&
              !job.points[1].move_z);
        CHECK(std::abs(job.points.back().q.z - spec.safe_z_mm) < 1e-9);
        CHECK(!job.points.back().move_xy);

        Elbow elbow = Elbow::Straight;
        double worst = 0.0, cut_length = 0.0;
        bool saw_power[4] = {false, false, false, false};
        for (std::size_t i = 1; i < job.points.size(); ++i) {
            const PlanPoint& a = job.points[i - 1];
            const PlanPoint& b = job.points[i];
            if (b.type != MoveType::Linear) continue;
            CHECK(b.laser && std::abs(b.p.z - spec.work_z_mm) < 1e-6);
            const Elbow now = kinematics.elbowOf(b.q);
            if (elbow == Elbow::Straight) elbow = now;
            CHECK(now == elbow || now == Elbow::Straight);
            // El robot interpola en articulaciones: aun entre puntos va recto
            const JointPos middle{(a.q.j1 + b.q.j1) / 2, (a.q.j2 + b.q.j2) / 2,
                                  (a.q.z + b.q.z) / 2};
            const CartPos p = kinematics.forward(middle);
            double nearest = 1e9;
            for (int side = 0; side < 4; ++side) {
                nearest = std::min(nearest, distanceToSegment(p, square.points[side],
                                                              square.points[(side + 1) % 4]));
            }
            worst = std::max(worst, nearest);
            cut_length += std::hypot(b.p.x - a.p.x, b.p.y - a.p.y);
            for (int k = 0; k < 4; ++k) saw_power[k] = saw_power[k] || b.power == square.power[k];
        }
        CHECK(worst < 0.01);
        CHECK(std::abs(cut_length - 160.0) < 1e-3);
        CHECK(saw_power[0] && saw_power[1] && saw_power[2] && saw_power[3]);
        // 160 mm a 1000 mm/min no pueden tardar menos de 9.6 s
        CHECK(job.duration() > 9.6);
        std::printf("cuadrado: %zu puntos, %.1f s, desviación máx %.5f mm\n",
                    job.points.size(), job.duration(), worst);
    }

    // Partiendo por debajo de la altura segura, primero sube
    const Plan low = planner.planJob({square}, speed, {85, 145, 0});
    checkPlan(kinematics, low, speed);
    if (low.ok()) {
        CHECK(!low.points[1].move_xy && low.points[1].move_z && low.points[1].q.z > 0.0);
    }

    // Dos trazos: entre ellos se viaja con el láser apagado
    Stroke line;
    line.points = {{center.x - 30, center.y - 40}, {center.x + 30, center.y - 40}};
    line.power = {0, 90};
    checkPlan(kinematics, planner.planJob({square, line}, speed, spec.home), speed);

    // Un trazo imposible cancela todo el trabajo
    Stroke outside;
    outside.points = {{0, 300}, {500, 300}};
    outside.power = {0, 90};
    const Plan refused = planner.planJob({square, outside}, speed, spec.home);
    CHECK(!refused.ok() && refused.points.empty());
    CHECK(refused.error.find("Trazo 2") != std::string::npos);
    CHECK(!planner.planJob({}, speed, spec.home).ok());
    CHECK(!planner.planJob({square}, 0.0, spec.home).ok());

    // Posición de partida fuera de límites
    CHECK(!planner.planJob({square}, speed, {250, 200, 10}).ok());
    CHECK(planner.planJob({square}, speed, {171.002, 200, 10}).ok());

    // --- Homing virtual: Z, luego codo, luego hombro ---
    const JointPos from{85, 145, 85};
    const Plan homing = planner.planJointMove(
        from, {{85, 145, 170}, {85, 291, 170}, {171, 291, 170}}, 500.0);
    checkPlan(kinematics, homing, 500.0);
    if (homing.ok()) {
        CHECK(same(homing.points.back().q, spec.home));
        // 85 mm + 146° + 86° a 500 /min
        CHECK(std::abs(homing.duration() - (85.0 + 146.0 + 86.0) / 500.0 * 60.0) < 1e-6);
        for (const PlanPoint& p : homing.points) {
            CHECK(!(p.q.z < 170.0 - 1e-9) || std::abs(p.q.j2 - 145) < 1e-9);
            CHECK(!(p.q.j2 < 291.0 - 1e-9) || std::abs(p.q.j1 - 85) < 1e-9);
        }
    }
    CHECK(!planner.planJointMove(from, {{172, 145, 85}}, 500.0).ok());
    const Plan still = planner.planJointMove(from, {from}, 500.0);
    CHECK(still.ok() && still.points.size() == 1);

    // --- JOG cartesiano ---
    const CartPos here = kinematics.forward({60, 200, 50});
    const Plan jog = planner.planLinearMove({60, 200, 50}, {here.x + 10, here.y, here.z}, 500.0);
    checkPlan(kinematics, jog, 500.0);
    if (jog.ok()) {
        CHECK(std::abs(jog.points.back().p.x - here.x - 10) < 1e-6);
        CHECK(std::abs(jog.points.back().p.y - here.y) < 1e-6);
        CHECK(kinematics.elbowOf(jog.points.back().q) == Elbow::Positive);
        CHECK(std::abs(jog.duration() - 10.0 / 500.0 * 60.0) < 1e-6);
    }
    // Desde home (J1 y J2 en su tope) solo se puede hacia -X
    const CartPos home = kinematics.forward(spec.home);
    CHECK(!planner.planLinearMove(spec.home, {home.x + 10, home.y, home.z}, 500.0).ok());
    checkPlan(kinematics,
              planner.planLinearMove(spec.home, {home.x - 10, home.y, home.z}, 500.0), 500.0);
    // Desde el brazo extendido se puede doblar
    const CartPos straight = kinematics.forward({90, 145.5, 50});
    checkPlan(kinematics,
              planner.planLinearMove({90, 145.5, 50}, {straight.x, straight.y - 10, 50}, 500.0),
              500.0);

    // --- De la imagen (Y hacia abajo) a la mesa: se voltea sin cambiar de sitio ---
    std::vector<Stroke> drawing(2);
    drawing[0].points = {{-10, 200}, {-10, 240}};  // en la imagen baja
    drawing[1].points = {{-10, 200}, {20, 210}};
    imageToTable(drawing);
    CHECK(drawing[0].points[0].y == 240 && drawing[0].points[1].y == 200);
    CHECK(drawing[1].points[1].y == 230 && drawing[1].points[1].x == 20);
    std::vector<Stroke> nothing;
    imageToTable(nothing);

    // La posición por defecto del CAM deja un diseño de 100 x 100 mm al alcance
    Stroke by_default;
    by_default.points = {{-50, 200}, {50, 200}, {50, 300}, {-50, 300}};
    by_default.power = {9, 9, 9, 9};
    by_default.closed = true;
    checkPlan(kinematics, planner.planJob({by_default}, speed, spec.home), speed);

    // --- Conversión a la simulación ---
    const auto sim = toSimulation(job);
    CHECK(sim->points.size() == job.points.size());
    CHECK(std::abs(sim->total_time - job.duration()) < 1e-12);

    if (failures == 0) std::printf("OK: planificador y cinemática\n");
    return failures == 0 ? 0 : 1;
}
