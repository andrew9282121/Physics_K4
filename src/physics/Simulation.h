// Simulation.h: желе, тарелка и пол; силы и интегрирование.
#pragma once

#include <vector>

#include "Config.h"
#include "Platform.h"
#include "SoftBody.h"

enum class Scene {
    Plate,    // 1. Желе на тарелке: толчки, подброс, вибрация
    Drop,     // 2. Падение с высоты на тарелку
    Stretch   // 3. Нижний слой закреплён, к верхнему приложена сила
};

// Величины, которые выводятся на экран и в CSV.
struct Diagnostics {
    double time = 0.0;           // с
    double kinetic = 0.0;        // Дж
    double elastic = 0.0;        // Дж, пружины + давление
    double volumeEnergy = 0.0;   // Дж, только давление
    double gravity = 0.0;        // Дж (от уровня пола)
    double volumeRatio = 1.0;    // V / V0
    double height = 0.0;         // расстояние между центрами верхнего и нижнего слоя, м
    double shearOffset = 0.0;    // смещение верхнего слоя относительно нижнего по X, м
    double bottomY = 0.0;        // средняя высота нижнего слоя, м
    double omegaMax = 0.0;       // оценка максимальной собственной частоты, рад/с
    double stabilityNumber = 0.0;  // ω_max·Δt (устойчиво при < 2)
    int pinnedCount = 0;
    bool exploded = false;
};

class Simulation {
public:
    Simulation();

    void reset(Scene scene);
    // Продвигает мир на frameTime секунд фиксированными шагами Δt.
    // Возвращает число сделанных подшагов.
    int advance(double frameTime);
    void step();  // ровно один шаг Δt

    // Управление
    void jolt(int direction) { platform_.shift(time_, direction); }
    void hop() { platform_.hop(time_); }
    void setVibration(bool on, double hz) { platform_.setVibration(on, hz, time_); }
    void setPull(bool on, double force) { pullActive_ = on; pullForce_ = force; }
    // Направление силы растяжения (по умолчанию вверх; вбок - для опыта на сдвиг).
    void setPullDirection(const Vec3& dir) { pullDir_ = dir.normalized(); }
    bool pullActive() const { return pullActive_; }

    // Захват мышью: «щипок» группы точек вокруг узла nodeIndex.
    void beginGrab(int nodeIndex, const Vec3& target);
    void moveGrab(const Vec3& target) { grabTarget_ = target; }
    void endGrab() { grabNodes_.clear(); grabNode_ = -1; }
    int grabbedNode() const { return grabNode_; }
    const Vec3& grabTarget() const { return grabTarget_; }

    PhysicsParams& params() { return params_; }
    const PhysicsParams& params() const { return params_; }
    const SoftBody& body() const { return body_; }
    const Platform& platform() const { return platform_; }
    Scene scene() const { return scene_; }
    double time() const { return time_; }
    bool exploded() const { return exploded_; }

    Diagnostics diagnostics() const;
    // Деформация пружины: (L − L0)/L0 - для раскраски.
    double springStrain(const Spring& s) const;

private:
    void computeForces();
    void addSpringForces();
    void addVolumeForces();
    void integrate(double dt);
    void applyPins();
    void handleContacts();
    void updateAdhesion();
    double springDamping(const Spring& s) const;

    Scene scene_ = Scene::Plate;
    SoftBody body_;
    Platform platform_;
    PhysicsParams params_;
    double time_ = 0.0;
    double accumulator_ = 0.0;
    bool exploded_ = false;

    bool clampBottom_ = false;      // сцена «растяжение»: низ жёстко закреплён
    bool pullActive_ = false;
    double pullForce_ = cfg::kDefaultPullForce;
    Vec3 pullDir_{0.0, 1.0, 0.0};

    int grabNode_ = -1;
    Vec3 grabTarget_;
    struct GrabLink { int node; Vec3 offset; };
    std::vector<GrabLink> grabNodes_;
};
