// Calibración automática de la dirección (sensor de ángulo externo por CAN + motor).
//
// Uso (ros2 run o directamente, SIN el launch de la dirección corriendo):
//   ros2 run caddy_ai2_ros2_control_system_steering_driver calibrate_steering
//       [can=can_steer_drv] [motor_id=1] [encoder_id=127] [ciclos=3] \
//       [vel_counts_s=15000] [steering_angle_range=0.5747] [margen=0.90]
//
// Qué hace (RUEDAS EN ALTO, alguien en la seta):
//   1. Arranca el drive y espera a tener motor habilitado y sensor válido.
//   2. Lleva la dirección despacio contra un tope hasta detectar que el motor
//      ya no avanza (bloqueo), registra motor y sensor, se retira un poco y
//      repite hacia el otro lado. Hace <ciclos> idas y vueltas.
//   3. Calcula:
//        - lectura media del sensor en cada tope y su dispersión,
//        - cero SIMÉTRICO = punto medio entre topes,
//        - relación motor/sensor por regresión lineal de todo el barrido,
//      y sugiere los parámetros del URDF (reading_encoder_*, actuator_encoder_*,
//      steering_command_limit = margen × rango) para que el ángulo útil sea
//      simétrico y no se apoye en los topes.
//   4. Deja la dirección en el cero calculado y apaga el drive.
//
// Ctrl+C en cualquier momento → QUICK_STOP y salida.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "caddy_ai2_ros2_control_system_steering_driver/steering_controller.hpp"

static std::atomic<bool> g_running{true};
static void signal_handler(int) { g_running = false; }

namespace {

constexpr double DT              = 0.02;    // 50 Hz
constexpr int32_t STALL_LAG      = 4000;    // counts de retraso que indican bloqueo
constexpr double STALL_TIME_S    = 0.30;    // tiempo con retraso > STALL_LAG
constexpr int32_t BACKOFF        = 4000;    // retirada tras tocar tope (counts)
constexpr double MAX_TRAVEL      = 400000;  // seguridad: recorrido máximo por barrido
constexpr double SWEEP_TIMEOUT_S = 40.0;

struct Regression {
    double n{0}, sx{0}, sy{0}, sxx{0}, sxy{0};
    void add(double x, double y) { n += 1; sx += x; sy += y; sxx += x * x; sxy += x * y; }
    bool fit(double& a, double& b) const {
        const double den = n * sxx - sx * sx;
        if (n < 10 || std::abs(den) < 1e-9) return false;
        a = (n * sxy - sx * sy) / den;
        b = (sy - a * sx) / n;
        return true;
    }
};

struct Stop { int32_t motor; int32_t sensor; };

class Runner {
public:
    explicit Runner(SteeringController& sc) : sc_(sc) {}

    // Un ciclo de control a 50 Hz con la consigna actual.
    bool tick(int32_t target) {
        const auto t0 = std::chrono::steady_clock::now();
        sc_.set_target_position(target);
        sc_.step(DT);
        if (sc_.has_fault()) {
            std::cerr << "\n[ERROR] FAULT en el drive — abortando\n";
            return false;
        }
        const auto rem = std::chrono::milliseconds(20) - (std::chrono::steady_clock::now() - t0);
        if (rem > std::chrono::milliseconds(0)) std::this_thread::sleep_for(rem);
        return g_running;
    }

    // Mantiene la consigna durante t segundos.
    bool hold(int32_t target, double t) {
        for (double e = 0; e < t; e += DT) if (!tick(target)) return false;
        return true;
    }

    // Barre en sentido dir (+1/−1 counts de motor) hasta bloqueo.
    bool seek(int dir, double speed, Regression& reg, Stop& stop) {
        const int32_t start = sc_.get_motor_position();
        double target = start;
        double stalled = 0.0, elapsed = 0.0;
        int print = 0;
        while (true) {
            target += dir * speed * DT;
            const int32_t tgt = static_cast<int32_t>(std::lround(target));
            if (!tick(tgt)) return false;
            elapsed += DT;
            const int32_t m = sc_.get_motor_position();
            const int32_t s = sc_.get_position();
            const int32_t lag = std::abs(tgt - m);
            if (lag < STALL_LAG / 2) reg.add(s, m);  // solo muestras en movimiento libre
            stalled = (lag > STALL_LAG) ? stalled + DT : 0.0;
            if (++print % 25 == 0) {
                std::cout << "    motor=" << std::setw(8) << m << "  sensor=" << std::setw(5) << s
                          << "  retraso=" << lag << "\n";
            }
            if (stalled >= STALL_TIME_S) break;
            if (std::abs(target - start) > MAX_TRAVEL || elapsed > SWEEP_TIMEOUT_S) {
                std::cerr << "[ERROR] No se detecta tope tras " << std::abs(target - start)
                          << " counts / " << elapsed << " s — abortando\n";
                return false;
            }
        }
        // Tope: media de 10 lecturas manteniendo la posición actual (sin empujar más)
        const int32_t here = sc_.get_motor_position();
        double sm = 0, ss = 0;
        for (int i = 0; i < 10; ++i) {
            if (!tick(here)) return false;
            sm += sc_.get_motor_position();
            ss += sc_.get_position();
        }
        stop = {static_cast<int32_t>(std::lround(sm / 10)), static_cast<int32_t>(std::lround(ss / 10))};
        std::cout << "  -> TOPE  motor=" << stop.motor << "  sensor=" << stop.sensor << "\n";
        // Retirada para no quedarse apoyado
        return hold(here - dir * BACKOFF, 0.6);
    }

    // Lleva el motor a 'goal' a velocidad limitada.
    bool go_to(int32_t goal, double speed) {
        double target = sc_.get_motor_position();
        while (std::abs(goal - target) > speed * DT) {
            target += (goal > target ? 1 : -1) * speed * DT;
            if (!tick(static_cast<int32_t>(std::lround(target)))) return false;
        }
        return hold(goal, 1.0);
    }

private:
    SteeringController& sc_;
};

double mean(const std::vector<int32_t>& v) {
    double s = 0; for (auto x : v) s += x; return v.empty() ? 0 : s / v.size();
}
double spread(const std::vector<int32_t>& v) {
    if (v.empty()) return 0;
    auto [mn, mx] = std::minmax_element(v.begin(), v.end());
    return *mx - *mn;
}

}  // namespace

int main(int argc, char* argv[])
{
    const std::string can_iface = (argc > 1) ? argv[1] : "can_steer_drv";
    const uint8_t motor_id   = (argc > 2) ? static_cast<uint8_t>(std::atoi(argv[2])) : 1;
    const uint8_t enc_id     = (argc > 3) ? static_cast<uint8_t>(std::atoi(argv[3])) : 127;
    const int     cycles     = (argc > 4) ? std::max(1, std::atoi(argv[4])) : 3;
    const double  speed      = (argc > 5) ? std::atof(argv[5]) : 15000.0;
    const double  range      = (argc > 6) ? std::atof(argv[6]) : 0.5747;
    const double  margin     = (argc > 7) ? std::atof(argv[7]) : 0.90;

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    std::cout << "=== Calibración de la dirección ===\n"
              << "  CAN " << can_iface << "  motor " << int(motor_id) << "  sensor " << int(enc_id)
              << "  ciclos " << cycles << "  vel " << speed << " counts/s\n"
              << "  rango supuesto ±" << range << " rad  margen " << margin << "\n"
              << "  RUEDAS EN ALTO. Ctrl+C = parada.\n"
              << "  (No lances a la vez system_steering.launch.py)\n\n";

    SteeringController sc(can_iface, motor_id, enc_id);
    if (!sc.init()) { std::cerr << "[ERROR] init() falló\n"; return 1; }

    // Esperar motor habilitado + sensor válido
    for (double t = 0; g_running && !sc.is_ready(); t += DT) {
        sc.cycle_read(DT);
        if (sc.has_fault() || t > 10.0) {
            std::cerr << "[ERROR] Sin motor habilitado o sin sensor (10 s)\n";
            sc.shutdown(); return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (!g_running) { sc.shutdown(); return 1; }

    Runner r(sc);
    if (!r.hold(sc.get_motor_position(), 0.5)) { sc.shutdown(); return 1; }
    std::cout << "[inicio] motor=" << sc.get_motor_position() << "  sensor=" << sc.get_position() << "\n";

    Regression reg;
    std::vector<int32_t> s_pos, s_neg, m_pos, m_neg;   // por sentido de motor
    bool ok = true;
    for (int c = 0; ok && c < cycles; ++c) {
        for (int dir : {+1, -1}) {
            std::cout << "\n[ciclo " << c + 1 << "/" << cycles << "] barrido motor "
                      << (dir > 0 ? "+" : "-") << "\n";
            Stop st{};
            if (!r.seek(dir, speed, reg, st)) { ok = false; break; }
            (dir > 0 ? s_pos : s_neg).push_back(st.sensor);
            (dir > 0 ? m_pos : m_neg).push_back(st.motor);
        }
    }

    double a = 0, b = 0;
    if (!ok || s_pos.empty() || s_neg.empty() || !reg.fit(a, b)) {
        std::cerr << "\n[ERROR] Calibración incompleta\n";
        sc.shutdown(); return 1;
    }

    // Convención del driver: tope IZQUIERDO = lectura de sensor MENOR (ángulo +range)
    const bool pos_is_left = mean(s_pos) < mean(s_neg);
    const double s_left  = pos_is_left ? mean(s_pos) : mean(s_neg);
    const double s_right = pos_is_left ? mean(s_neg) : mean(s_pos);
    const double d_left  = pos_is_left ? spread(s_pos) : spread(s_neg);
    const double d_right = pos_is_left ? spread(s_neg) : spread(s_pos);
    const double s_zero  = 0.5 * (s_left + s_right);               // cero simétrico

    // a = counts de motor por count de sensor; rad por count de sensor = −2r/(right−left)
    const double rad_per_s   = -2.0 * range / (s_right - s_left);
    const double motor_per_rad = a / rad_per_s;
    const double act_left  =  motor_per_rad * range;                // counts relativos (+range)
    const double act_right = -motor_per_rad * range;
    const double limit     = margin * range;
    const double deg_sensor = (s_right - s_left) * 360.0 / 4096.0;

    std::cout << std::fixed << std::setprecision(1)
              << "\n=== Resultado ===\n"
              << "  Tope izquierdo (sensor): " << s_left  << "  (dispersión " << d_left  << ")\n"
              << "  Tope derecho  (sensor): " << s_right << "  (dispersión " << d_right << ")\n"
              << "  Cero simétrico        : " << s_zero << "\n"
              << "  Motor +counts gira a la " << (pos_is_left ? "IZQUIERDA" : "DERECHA") << "\n"
              << std::setprecision(0)
              << "  Relación motor/ángulo : " << motor_per_rad << " counts/rad (con rango ±"
              << std::setprecision(4) << range << ")\n"
              << std::setprecision(1)
              << "  Recorrido del eje del sensor: " << deg_sensor
              << "° si son 4096 counts/vuelta\n"
              << "\n  Parámetros sugeridos para system_steering.ros2_control.urdf:\n"
              << std::setprecision(0)
              << "    <param name=\"reading_encoder_left\">" << s_left << "</param>\n"
              << "    <param name=\"reading_encoder_right\">" << s_right << "</param>\n"
              << "    <param name=\"reading_encoder_zero_position\">" << s_zero << "</param>\n"
              << "    <param name=\"actuator_encoder_left\">" << act_left << "</param>\n"
              << "    <param name=\"actuator_encoder_right\">" << act_right << "</param>\n"
              << std::setprecision(4)
              << "    <param name=\"steering_command_limit\">" << limit << "</param>\n\n";

    // Dejar la dirección en el cero simétrico
    const int32_t m_zero = static_cast<int32_t>(std::lround(a * s_zero + b));
    std::cout << "[final] Llevando al cero simétrico (motor≈" << m_zero << ")...\n";
    if (r.go_to(m_zero, speed)) {
        std::cout << "[final] motor=" << sc.get_motor_position()
                  << "  sensor=" << sc.get_position() << " (objetivo " << std::setprecision(0)
                  << s_zero << ")\n";
    }
    sc.shutdown();
    return 0;
}
