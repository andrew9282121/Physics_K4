// Simulation.h: желе, тарелка и пол; силы и интегрирование.
#pragma once

#include <vector>

#include "Config.h"
#include "Platform.h"
#include "SoftBody.h"

enum class Scene {
    Plate,    // 1. Желе на тарелке: толчки, подброс, вибрация
    Drop,     // 2. Падение с высоты на тарелку
    Stretch,  // 3. Нижний слой закреплён, к верхнему приложена сила
    Sphere    // 4. Твёрдый шар падает на желе, стоящее на тарелке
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
    int sphereContacts = 0;      // сколько точек сейчас касаются шара
    int selfContacts = 0;        // сколько пар точек сейчас столкнулись друг с другом
    double sphereSpeed = 0.0;    // м/с
    double sphereGap = 0.0;      // от низа шара до тарелки, м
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

    // Шар: есть только в сцене Sphere.
    bool hasSphere() const { return scene_ == Scene::Sphere; }
    const Vec3& spherePos() const { return spherePos_; }
    const Vec3& sphereVel() const { return sphereVel_; }
    double sphereRadius() const { return cfg::kSphereRadius; }
    // Масса и смещение по X применяются при следующем reset.
    void setSphereMass(double m) { sphereMass_ = m; }
    double sphereMass() const { return sphereMass_; }
    void setSphereOffset(double dx) { sphereOffset_ = dx; }
    double sphereOffset() const { return sphereOffset_; }
    // Наибольшее проникновение точки в шар с последнего reset, м (проверка контакта).
    double maxSpherePenetration() const { return maxSpherePenetration_; }
    // Сколько раз срабатывали самостолкновения с последнего reset.
    int totalSelfContacts() const { return totalSelfContacts_; }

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
    void handleSphereContacts();
    void handleSelfCollisions();
    bool connected(int a, int b) const { return connected_[a * body_.nodes().size() + b] != 0; }
    // Контакт точки с поверхностью (нормаль n, скорость поверхности surfaceVel).
    void resolveContact(Node& node, const Vec3& n, const Vec3& surfaceVel) const;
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

    // Самостолкновения: таблица «связаны пружиной» и пространственный хеш.
    std::vector<unsigned char> connected_;
    std::vector<int> hashHead_, hashNext_, visitStamp_;
    int selfContacts_ = 0;
    int totalSelfContacts_ = 0;  // сумма за всё время с reset (для опытов)

    Vec3 spherePos_, sphereVel_;
    double sphereMass_ = cfg::kDefaultSphereMass;
    double sphereOffset_ = 0.0;
    double maxSpherePenetration_ = 0.0;

    int grabNode_ = -1;
    Vec3 grabTarget_;
    struct GrabLink { int node; Vec3 offset; };
    std::vector<GrabLink> grabNodes_;
};
