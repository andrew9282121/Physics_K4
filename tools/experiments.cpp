// experiments.cpp: численные эксперименты для отчёта (без графики).
// Запуск: jelly_experiments [stretch|stability|drop|wobble|energy|sphere|self]
//         без аргумента - все опыты; таблицы в консоль + CSV в папку results/
//
//  1. Растяжение: при одинаковой силе более жёсткое тело деформируется меньше.
//  2. Устойчивость: критический шаг Δt для разных k и сравнение с оценкой 2/ω_max.
//  3. Падение с высоты: скорость удара, сжатие, влияние Δt и k.
//  4. Колебания после толчка: период, логарифмический декремент, сравнение с теорией.
//  5. Энергия: полуявный vs явный Эйлер; затухание при разных ζ.
//  6. Шар падает на желе: скорость удара, проникание, энергия.
//  7. Самостолкновения: мягкое желе с ними и без них.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <direct.h>
#include <windows.h>
#define MAKE_DIR(p) _mkdir(p)
#else
#include <sys/stat.h>
#define MAKE_DIR(p) mkdir(p, 0755)
#endif

#include "physics/Simulation.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSettleTime = 3.0;      // с - время успокоения перед измерением
constexpr double kSettleDamping = 0.5;   // ζ при успокоении (быстрее затухает)

void run(Simulation& sim, double seconds) {
    const int steps = static_cast<int>(std::round(seconds / sim.params().timeStep));
    for (int i = 0; i < steps && !sim.exploded(); ++i) sim.step();
}

// Аффинная (верхняя) оценка жёсткости решётки: все пружины деформируются
// так, как если бы деформация была однородной. Для растяжения по Y:
//   δ_пружины = ε·L0·n_y²  →  K = Σ k_s·L0²·n_y⁴ / H²
// Для сдвига верха по X:  δ = γ·L0·n_x·n_y  →  K_сдв = Σ k_s·L0²·n_x²·n_y² / H²
void affineStiffness(const Simulation& sim, double& kStretch, double& kShear) {
    const auto& nodes = sim.body().nodes();
    const double H = cfg::kCubeSize;
    kStretch = kShear = 0.0;
    for (const Spring& s : sim.body().springs()) {
        const Vec3 d = nodes[s.b].restPos - nodes[s.a].restPos;
        const double L = d.length();
        const Vec3 n = d / L;
        const double k = sim.params().stiffness * s.stiffnessScale;
        kStretch += k * L * L * std::pow(n.y, 4);
        kShear += k * L * L * n.x * n.x * n.y * n.y;
    }
    kStretch /= H * H;
    kShear /= H * H;
}

void experimentStretch() {
    std::printf("\n=== 1. Растяжение закреплённого куба силой F = %.1f Н ===\n",
                cfg::kDefaultPullForce);
    std::printf("%7s %10s %10s %12s %12s %12s %10s\n", "k,Н/м", "просад.мм", "Δh,мм",
                "K_sim,Н/м", "K_афф,Н/м", "K_посл,Н/м", "K_sim/k");
    std::ofstream csv("results/stretch.csv");
    csv << "k,volume,sag_mm,dh_mm,K_sim,K_affine,K_series\n";
    for (bool volume : {false, true}) {
        std::printf("-- сохранение объёма: %s\n", volume ? "ВКЛ" : "ВЫКЛ");
        for (double k : {30.0, 60.0, 120.0, 240.0, 480.0}) {
            Simulation sim;
            sim.params() = PhysicsParams();
            sim.params().stiffness = k;
            sim.params().dampingRatio = kSettleDamping;
            sim.params().volumePreservation = volume;
            sim.reset(Scene::Stretch);
            run(sim, kSettleTime);
            const double hGravity = sim.diagnostics().height;
            sim.setPull(true, cfg::kDefaultPullForce);
            run(sim, kSettleTime);
            const double hPulled = sim.diagnostics().height;
            const double dh = hPulled - hGravity;
            const double kSim = cfg::kDefaultPullForce / dh;
            double kAff, kSh;
            affineStiffness(sim, kAff, kSh);
            const int n = cfg::kGridN;
            const double kSeries = k * n * n / (n - 1);  // только вертикальные пружины
            std::printf("%7.0f %10.2f %10.2f %12.0f %12.0f %12.0f %10.2f\n", k,
                        (cfg::kCubeSize - hGravity) * 1000, dh * 1000, kSim, kAff, kSeries, kSim / k);
            csv << k << ',' << volume << ',' << (cfg::kCubeSize - hGravity) * 1000 << ','
                << dh * 1000 << ',' << kSim << ',' << kAff << ',' << kSeries << '\n';
        }
    }
}

// Устойчива ли модель при данном шаге: толчок + 2 с, энергия не уходит в бесконечность.
bool stableAt(double k, double dt, Integrator integrator, double zeta) {
    Simulation sim;
    sim.params() = PhysicsParams();
    sim.params().stiffness = k;
    sim.params().timeStep = dt;
    sim.params().integrator = integrator;
    sim.params().dampingRatio = zeta;
    sim.reset(Scene::Plate);
    run(sim, 0.2);
    sim.jolt(+1);
    run(sim, 2.0);
    if (sim.exploded()) return false;
    return sim.diagnostics().kinetic < 100.0;  // Дж - заведомо «разлёт»
}

double criticalStep(double k, Integrator integrator, double zeta) {
    double dt = 0.00002;
    double lastStable = 0.0;
    while (dt < 0.02) {
        if (!stableAt(k, dt, integrator, zeta)) break;
        lastStable = dt;
        dt *= 1.08;
    }
    return lastStable;
}

void experimentStability() {
    std::printf("\n=== 2. Критический шаг по времени ===\n");
    std::printf("%7s %6s %12s %14s %14s %14s\n", "k,Н/м", "ζ", "ω_max,рад/с", "2/ω_max,мс",
                "Δt_кр п/неяв,мс", "Δt_кр явн,мс");
    std::ofstream csv("results/stability.csv");
    csv << "k,zeta,omega_max,estimate_ms,semi_implicit_ms,explicit_ms\n";
    for (double k : {60.0, 240.0, 960.0}) {
        for (double zeta : {0.04, 0.3}) {
            Simulation sim;
            sim.params().stiffness = k;
            const double omega = sim.diagnostics().omegaMax;
            const double semi = criticalStep(k, Integrator::SemiImplicitEuler, zeta);
            const double expl = criticalStep(k, Integrator::ExplicitEuler, zeta);
            std::printf("%7.0f %6.2f %12.0f %14.3f %14.3f %14.3f\n", k, zeta, omega,
                        2.0 / omega * 1000, semi * 1000, expl * 1000);
            csv << k << ',' << zeta << ',' << omega << ',' << 2.0 / omega * 1000 << ','
                << semi * 1000 << ',' << expl * 1000 << '\n';
        }
    }
}

struct DropResult {
    double impactTime = 0, impactSpeed = 0, minHeight = 1, maxBounce = 0, minVolume = 1;
    double settleHeight = 0;
};

DropResult simulateDrop(double k, double dt, bool volume, std::ofstream* csv) {
    Simulation sim;
    sim.params() = PhysicsParams();
    sim.params().stiffness = k;
    sim.params().timeStep = dt;
    sim.params().volumePreservation = volume;
    sim.reset(Scene::Drop);
    DropResult r;
    const double plateTop = sim.platform().position().y;
    bool impacted = false;
    double prevVy = 0;
    const int steps = static_cast<int>(3.0 / dt);
    const int logEvery = std::max(1, static_cast<int>(0.002 / dt));
    for (int i = 0; i < steps && !sim.exploded(); ++i) {
        sim.step();
        const Diagnostics d = sim.diagnostics();
        double vy = 0, mass = 0;
        for (const Node& node : sim.body().nodes()) { vy += node.v.y * node.mass; mass += node.mass; }
        vy /= mass;
        const double gap = d.bottomY - plateTop;
        if (!impacted && gap < 1e-4) {
            impacted = true;
            r.impactTime = d.time;
            r.impactSpeed = -prevVy;
        }
        if (impacted) {
            r.minHeight = std::min(r.minHeight, d.height);
            r.maxBounce = std::max(r.maxBounce, gap);
            r.minVolume = std::min(r.minVolume, d.volumeRatio);
        }
        prevVy = vy;
        if (csv && i % logEvery == 0) {
            *csv << d.time << ',' << d.height << ',' << gap << ',' << d.kinetic << ','
                 << d.elastic << ',' << d.volumeRatio << '\n';
        }
    }
    r.settleHeight = sim.diagnostics().height;
    return r;
}

void experimentDrop() {
    const double h = cfg::kDropHeight;
    std::printf("\n=== 3. Падение с высоты h = %.2f м ===\n", h);
    std::printf("Теория: t = √(2h/g) = %.3f с, v = √(2gh) = %.3f м/с\n",
                std::sqrt(2 * h / cfg::kGravity), std::sqrt(2 * cfg::kGravity * h));

    std::ofstream series("results/drop_series.csv");
    series << "t,height,gap,E_kin,E_el,volume\n";
    std::ofstream csv("results/drop.csv");
    csv << "case,k,dt_ms,volume,impact_t,impact_v,min_height_mm,compression_pct,bounce_mm,min_volume_pct\n";
    auto print = [&](const char* name, double k, double dt, bool vol, const DropResult& r) {
        std::printf("%-10s k=%5.0f Δt=%5.2fмс V:%s  t_уд=%.3f v_уд=%.3f  h_min=%.1fмм (сжатие %.1f%%)"
                    "  отскок=%.1fмм  V_min=%.1f%%\n",
                    name, k, dt * 1000, vol ? "вкл " : "выкл", r.impactTime, r.impactSpeed,
                    r.minHeight * 1000, (1 - r.minHeight / cfg::kCubeSize) * 100,
                    r.maxBounce * 1000, r.minVolume * 100);
        csv << name << ',' << k << ',' << dt * 1000 << ',' << vol << ',' << r.impactTime << ','
            << r.impactSpeed << ',' << r.minHeight * 1000 << ','
            << (1 - r.minHeight / cfg::kCubeSize) * 100 << ',' << r.maxBounce * 1000 << ','
            << r.minVolume * 100 << '\n';
    };

    print("base", 60, 0.0005, true, simulateDrop(60, 0.0005, true, &series));
    std::printf("-- влияние жёсткости:\n");
    for (double k : {30.0, 120.0, 300.0}) print("k", k, 0.0005, true, simulateDrop(k, 0.0005, true, nullptr));
    std::printf("-- влияние шага по времени:\n");
    for (double dt : {0.0001, 0.00025, 0.001, 0.002, 0.003}) {
        print("dt", 60, dt, true, simulateDrop(60, dt, true, nullptr));
    }
    std::printf("-- без сохранения объёма:\n");
    print("novol", 60, 0.0005, false, simulateDrop(60, 0.0005, false, nullptr));
}

struct WobbleResult { double period = 0, decrement = 0, zetaEff = 0, amplitude = 0; };

WobbleResult simulateWobble(double k, double zeta, std::ofstream* csv) {
    Simulation sim;
    sim.params() = PhysicsParams();
    sim.params().stiffness = k;
    sim.params().dampingRatio = zeta;
    sim.reset(Scene::Plate);
    sim.params().dampingRatio = kSettleDamping;
    run(sim, 1.5);
    sim.params().dampingRatio = zeta;
    const double base = sim.diagnostics().shearOffset;
    const double t0 = sim.time();
    sim.jolt(+1);
    run(sim, cfg::kShiftDuration);  // ждём окончания движения тарелки

    std::vector<double> t, s;
    const double dt = sim.params().timeStep;
    for (int i = 0; i < static_cast<int>(4.0 / dt); ++i) {
        sim.step();
        const Diagnostics d = sim.diagnostics();
        t.push_back(d.time);
        s.push_back(d.shearOffset - base);
        if (csv && i % 4 == 0) {
            *csv << zeta << ',' << d.time - t0 << ',' << (d.shearOffset - base) * 1000 << ','
                 << d.kinetic + d.elastic << '\n';
        }
    }
    // Пики |s| между соседними пересечениями нуля.
    std::vector<double> peaks, crossings;
    double peak = 0;
    for (size_t i = 1; i < s.size(); ++i) {
        peak = std::max(peak, std::fabs(s[i]));
        if ((s[i - 1] < 0) != (s[i] < 0)) {
            crossings.push_back(t[i]);
            if (crossings.size() > 1) peaks.push_back(peak);
            peak = 0;
        }
    }
    WobbleResult r;
    if (crossings.size() >= 4) {
        r.period = 2.0 * (crossings.back() - crossings.front()) / (crossings.size() - 1);
    }
    if (peaks.size() >= 3) {
        // Пики полупериодов чередуют знак, полный период - через один.
        const int cycles = static_cast<int>(std::min<size_t>(peaks.size() - 1, 6)) / 2 * 2;
        if (cycles >= 2) {
            r.decrement = std::log(peaks[0] / peaks[cycles]) / (cycles / 2.0);
            r.zetaEff = r.decrement / std::sqrt(4 * kPi * kPi + r.decrement * r.decrement);
        }
        r.amplitude = peaks[0];
    }
    return r;
}

// Статическая сдвиговая жёсткость: низ зажат, к верхнему слою - горизонтальная сила.
double staticShearStiffness(double k) {
    const double force = 1.0;  // Н - малая, чтобы остаться в линейной области
    Simulation sim;
    sim.params() = PhysicsParams();
    sim.params().stiffness = k;
    sim.params().dampingRatio = kSettleDamping;
    sim.reset(Scene::Stretch);
    run(sim, kSettleTime);
    const double x0 = sim.diagnostics().shearOffset;
    sim.setPullDirection(Vec3(1.0, 0.0, 0.0));
    sim.setPull(true, force);
    run(sim, kSettleTime);
    return force / (sim.diagnostics().shearOffset - x0);
}

// Эффективная (приведённая) масса по Рэлею для линейной формы колебаний u(y) = u_верх·y/H.
double rayleighMass(const Simulation& sim) {
    const int n = sim.body().gridN();
    double m = 0.0;
    for (const Node& node : sim.body().nodes()) {
        const double s = static_cast<double>(node.j) / (n - 1);
        m += node.mass * s * s;
    }
    return m;
}

void experimentWobble() {
    std::printf("\n=== 4. Колебания после толчка тарелки ===\n");
    std::ofstream series("results/wobble_series.csv");
    series << "zeta,t,shear_mm,energy_J\n";
    std::ofstream csv("results/wobble.csv");
    csv << "k,zeta,period_s,freq_hz,freq_affine_hz,K_shear_static,M_eff,freq_static_hz,amplitude_mm,log_decrement,zeta_eff\n";
    std::printf("%6s %5s %7s %7s %9s %9s %9s %7s %7s %7s\n", "k", "ζ", "T,с", "f,Гц",
                "f_афф,Гц", "K_сдв,Н/м", "f_стат,Гц", "A1,мм", "λ", "ζ_эфф");
    for (double k : {20.0, 60.0, 400.0}) {
        const double kShStatic = staticShearStiffness(k);
        for (double zeta : {0.02, 0.04, 0.1, 0.2}) {
            if (k != 60.0 && zeta != 0.04) continue;
            const WobbleResult r = simulateWobble(k, zeta, k == 60.0 ? &series : nullptr);
            Simulation sim;
            sim.params().stiffness = k;
            double kAff, kSh;
            affineStiffness(sim, kAff, kSh);
            // (а) Сдвиговая «балка», закреплённая снизу: f = (1/4H)·√(G/ρ), G = K_сдв·H/A
            const double H = cfg::kCubeSize, A = H * H;
            const double G = kSh * H / A;
            const double fAffine = std::sqrt(G / cfg::kJellyDensity) / (4 * H);
            // (б) Осциллятор «масса на пружине»: f = (1/2π)·√(K_сдв,стат / M_эфф)
            const double mEff = rayleighMass(sim);
            const double fStatic = std::sqrt(kShStatic / mEff) / (2 * kPi);
            const double f = r.period > 0 ? 1.0 / r.period : 0;
            std::printf("%6.0f %5.2f %7.3f %7.2f %9.2f %9.0f %9.2f %7.1f %7.3f %7.3f\n", k, zeta,
                        r.period, f, fAffine, kShStatic, fStatic, r.amplitude * 1000, r.decrement,
                        r.zetaEff);
            csv << k << ',' << zeta << ',' << r.period << ',' << f << ',' << fAffine << ','
                << kShStatic << ',' << mEff << ',' << fStatic << ',' << r.amplitude * 1000 << ','
                << r.decrement << ',' << r.zetaEff << '\n';
        }
    }
}

void experimentIntegrators() {
    std::printf("\n=== 5. Энергия без демпфирования и без воздуха: полуявный vs явный Эйлер (Δt = 0,5 мс) ===\n");
    std::ofstream csv("results/integrators.csv");
    csv << "method,t,energy_J\n";
    for (Integrator integ : {Integrator::SemiImplicitEuler, Integrator::ExplicitEuler}) {
        Simulation sim;
        sim.params() = PhysicsParams();
        sim.params().dampingRatio = 0.0;
        sim.params().integrator = integ;
        sim.reset(Scene::Stretch);  // зажатый куб: никаких контактов, чистая проверка метода
        sim.params().integrator = Integrator::SemiImplicitEuler;
        sim.params().dampingRatio = kSettleDamping;
        run(sim, 2.0);
        sim.params().dampingRatio = 0.0;
        sim.params().airDrag = 0.0;
        sim.params().integrator = integ;
        sim.setPull(true, 10.0);
        run(sim, 0.05);
        sim.setPull(false, 0.0);
        const char* name = integ == Integrator::SemiImplicitEuler ? "semi" : "explicit";
        double e0 = -1;
        for (int i = 0; i < 2000 && !sim.exploded(); ++i) {
            run(sim, 0.001);
            const Diagnostics d = sim.diagnostics();
            const double e = d.kinetic + d.elastic + d.gravity;
            if (e0 < 0) e0 = e;
            csv << name << ',' << d.time << ',' << e << '\n';
        }
        const Diagnostics d = sim.diagnostics();
        std::printf("%-9s E(0)=%.4f Дж  E(2с)=%s  взрыв: %s\n", name, e0,
                    sim.exploded() ? "—" : std::to_string(d.kinetic + d.elastic + d.gravity).c_str(),
                    sim.exploded() ? "ДА" : "нет");
    }
}

struct SphereResult {
    double impactSpeed = 0;     // скорость шара в момент касания желе, м/с
    double fallHeight = 0;      // сколько шар пролетел до касания, м (верх желе успевает просесть)
    double maxPenetration = 0;  // наибольшее проникновение точки в шар, мм
    double maxSink = 0;         // наибольшая глубина вмятины, мм
    double restSink = 0;        // вмятина в конце, мм
    double bounce = 0;          // высота отскока шара после удара, мм
    int maxContacts = 0;        // наибольшее число точек на шаре
    bool onJelly = false;       // шар в конце лежит на желе
    double minVolume = 1;
    double maxEnergyRise = 0;   // наибольший рост полной энергии за шаг, Дж (должен быть 0)
    bool exploded = false;
};

SphereResult simulateSphere(double mass, double offset, double k, std::ofstream* series) {
    Simulation sim;
    sim.params() = PhysicsParams();
    sim.params().stiffness = k;
    sim.setSphereMass(mass);
    sim.setSphereOffset(offset);
    sim.reset(Scene::Sphere);
    const double jellyTop = sim.platform().position().y + cfg::kCubeSize;
    const double R = cfg::kSphereRadius;
    SphereResult r;
    bool touched = false, rising = false;
    double lowest = 1e9;
    const double startY = sim.spherePos().y;
    double prevEnergy = 1e9;
    const int steps = static_cast<int>(std::round(3.0 / sim.params().timeStep));
    for (int i = 0; i < steps && !sim.exploded(); ++i) {
        const double vBefore = sim.sphereVel().length();
        sim.step();
        const Diagnostics d = sim.diagnostics();
        const double sink = jellyTop - (sim.spherePos().y - R);
        if (!touched && d.sphereContacts > 0) {
            touched = true;
            r.impactSpeed = vBefore;
            r.fallHeight = startY - sim.spherePos().y;
        }
        if (touched) {
            r.maxSink = std::max(r.maxSink, sink);
            lowest = std::min(lowest, sim.spherePos().y);
            if (sim.sphereVel().y > 0) rising = true;
            if (rising && i * sim.params().timeStep < 1.0) {
                r.bounce = std::max(r.bounce, sim.spherePos().y - lowest);
            }
        }
        const double energy = d.kinetic + d.elastic + d.gravity;
        r.maxEnergyRise = std::max(r.maxEnergyRise, energy - prevEnergy);
        prevEnergy = energy;
        r.maxContacts = std::max(r.maxContacts, d.sphereContacts);
        r.minVolume = std::min(r.minVolume, d.volumeRatio);
        if (series && i % 10 == 0) {
            *series << d.time << ',' << sim.spherePos().y << ',' << sim.sphereVel().y << ','
                    << d.sphereContacts << ',' << d.kinetic << ',' << d.kinetic + d.elastic + d.gravity
                    << '\n';
        }
    }
    const Diagnostics d = sim.diagnostics();
    r.restSink = (jellyTop - (sim.spherePos().y - R)) * 1000;
    r.maxSink *= 1000;
    r.bounce *= 1000;
    r.onJelly = d.sphereContacts > 0;
    r.maxPenetration = sim.maxSpherePenetration() * 1000.0;
    r.exploded = sim.exploded();
    return r;
}

void experimentSphere() {
    const double h = cfg::kSphereDropGap;
    std::printf("\n=== 6. Шар R = %.0f мм падает на желе с высоты %.2f м ===\n",
                cfg::kSphereRadius * 1000, h);
    std::printf("Теория: v = √(2gh), h - сколько шар реально пролетел (верх желе успевает просесть)\n");
    std::ofstream series("results/sphere_series.csv");
    series << "t,ball_y,ball_vy,contacts,E_kin,E_total\n";
    std::ofstream csv("results/sphere.csv");
    csv << "mass,offset_mm,k,impact_v,max_sink_mm,rest_sink_mm,bounce_mm,max_penetration_mm,"
           "max_contacts,on_jelly,min_volume_pct,exploded\n";
    auto print = [&](double m, double off, double k, const SphereResult& r) {
        std::printf("m=%.2fкг смещ=%3.0fмм k=%4.0f  h=%.1fмм v_уд=%.3f (теория %.3f)  вмятина: макс %5.1f, в конце %4.1fмм"
                    "  отскок=%4.1fмм  проникание=%.2fмм  точек на шаре ≤%2d  %s%s\n",
                    m, off * 1000, k, r.fallHeight * 1000, r.impactSpeed,
                    std::sqrt(2 * cfg::kGravity * r.fallHeight), r.maxSink, r.restSink, r.bounce,
                    r.maxPenetration, r.maxContacts, r.onJelly ? "лежит на желе" : "скатился",
                    r.exploded ? "  РАЗЛЁТ!" : "");
        csv << m << ',' << off * 1000 << ',' << k << ',' << r.impactSpeed << ',' << r.maxSink << ','
            << r.restSink << ',' << r.bounce << ',' << r.maxPenetration << ',' << r.maxContacts << ','
            << r.onJelly << ',' << r.minVolume * 100 << ',' << r.exploded << '\n';
    };
    const double m0 = cfg::kDefaultSphereMass, k0 = cfg::kDefaultStiffness;
    const SphereResult base = simulateSphere(m0, 0.0, k0, &series);
    print(m0, 0.0, k0, base);
    std::printf("   полная энергия за 3 с ни на одном шаге не выросла: %s (макс. рост %.1e Дж)\n",
                base.maxEnergyRise <= 1e-9 ? "да" : "НЕТ", base.maxEnergyRise);
    std::printf("-- влияние массы шара:\n");
    for (double m : {0.1, 0.5}) print(m, 0.0, k0, simulateSphere(m, 0.0, k0, nullptr));
    std::printf("-- влияние жёсткости желе:\n");
    for (double k : {30.0, 150.0, 400.0}) print(m0, 0.0, k, simulateSphere(m0, 0.0, k, nullptr));
    std::printf("-- шар падает ближе к краю:\n");
    for (double off : {0.015, 0.03}) print(m0, off, k0, simulateSphere(m0, off, k0, nullptr));
}

// Наименьшее расстояние между точками, не связанными пружиной (перебор всех пар).
double minUnconnectedGap(const Simulation& sim) {
    const auto& nodes = sim.body().nodes();
    const std::size_t n = nodes.size();
    std::vector<char> linked(n * n, 0);
    for (const Spring& s : sim.body().springs()) linked[s.a * n + s.b] = linked[s.b * n + s.a] = 1;
    double best = 1e9;
    for (std::size_t a = 0; a < n; ++a)
        for (std::size_t b = a + 1; b < n; ++b)
            if (!linked[a * n + b]) best = std::min(best, (nodes[a].x - nodes[b].x).length());
    return best;
}

void experimentSelfCollision() {
    std::printf("\n=== 7. Самостолкновения (r = %.0f мм), 3 с симуляции ===\n",
                cfg::kSelfCollisionRadius * 1000);
    std::ofstream csv("results/self_collision.csv");
    csv << "case,k,volume,ball_kg,self,min_gap_mm,min_volume_pct,contacts,exploded\n";
    struct Case { const char* name; Scene scene; double k; bool volume; double ball; };
    const Case cases[] = {
        {"падение, k=60", Scene::Drop, 60, true, 0.0},
        {"падение, k=10", Scene::Drop, 10, true, 0.0},
        {"падение, k=10, без давления", Scene::Drop, 10, false, 0.0},
        {"шар 0,5 кг, k=10", Scene::Sphere, 10, true, 0.5},
    };
    std::printf("%-30s %-5s %12s %8s %10s\n", "опыт", "самост", "мин. зазор,мм", "V_min,%", "срабатываний");
    for (const Case& c : cases) {
        for (bool self : {false, true}) {
            Simulation sim;
            sim.params() = PhysicsParams();
            sim.params().stiffness = c.k;
            sim.params().volumePreservation = c.volume;
            sim.params().selfCollision = self;
            if (c.ball > 0) sim.setSphereMass(c.ball);
            sim.reset(c.scene);
            double gap = 1e9, vmin = 1e9;
            const int steps = static_cast<int>(std::round(3.0 / sim.params().timeStep));
            for (int i = 0; i < steps && !sim.exploded(); ++i) {
                sim.step();
                if (i % 10 == 0) {
                    gap = std::min(gap, minUnconnectedGap(sim));
                    vmin = std::min(vmin, sim.diagnostics().volumeRatio);
                }
            }
            std::printf("%-30s %-5s %12.1f %8.0f %10d%s\n", c.name, self ? "вкл" : "выкл", gap * 1000,
                        vmin * 100, sim.totalSelfContacts(), sim.exploded() ? "  РАЗЛЁТ!" : "");
            csv << c.name << ',' << c.k << ',' << c.volume << ',' << c.ball << ',' << self << ','
                << gap * 1000 << ',' << vmin * 100 << ',' << sim.totalSelfContacts() << ','
                << sim.exploded() << '\n';
        }
    }
    std::printf("Без самостолкновений точки разных слоёв проходят друг сквозь друга (зазор ≈ 0),\n"
                "мягкое желе без давления выворачивается наизнанку (объём ≤ 0).\n");
}

}  // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    MAKE_DIR("results");
    Simulation info;
    std::printf("Модель: куб %d×%d×%d точек, ребро %.2f м, масса %.3f кг, пружин %zu\n",
                cfg::kGridN, cfg::kGridN, cfg::kGridN, cfg::kCubeSize, info.body().totalMass(),
                info.body().springs().size());
    const std::string only = argc > 1 ? argv[1] : "";
    if (only.empty() || only == "stretch") experimentStretch();
    if (only.empty() || only == "stability") experimentStability();
    if (only.empty() || only == "drop") experimentDrop();
    if (only.empty() || only == "wobble") experimentWobble();
    if (only.empty() || only == "energy") experimentIntegrators();
    if (only.empty() || only == "sphere") experimentSphere();
    if (only.empty() || only == "self") experimentSelfCollision();
    std::printf("\nCSV сохранены в папку results/\n");
    return 0;
}
