// Config.h: все константы модели. Единицы СИ (м, кг, с, Н).
#pragma once

namespace cfg {

// Окружение
constexpr double kGravity = 9.81;           // ускорение свободного падения, м/с²

// Геометрия и масса желе
constexpr int    kGridN = 6;                // точек вдоль ребра куба (6×6×6 = 216 масс)
constexpr double kCubeSize = 0.10;          // ребро куба, м (10 см)
constexpr double kJellyDensity = 1050.0;    // плотность желатина, кг/м³ (≈ вода)

// Жёсткость диагональных и изгибных пружин в долях от основной k
constexpr double kShearStiffnessRatio = 0.7;   // сдвиговые (диагонали граней и куба)
constexpr double kBendStiffnessRatio = 0.3;    // изгибные (через одну точку)

// Значения по умолчанию
constexpr double kDefaultStiffness = 60.0;     // k, Н/м
constexpr double kDefaultDampingRatio = 0.04;  // ζ, доля от критического демпфирования
constexpr double kDefaultTimeStep = 0.0005;    // Δt, с (0,5 мс)
constexpr double kDefaultFriction = 0.8;       // μ, коэффициент трения о тарелку
constexpr double kDefaultVolumeStiffness = 4000.0; // K_V, Па - «упругость объёма»
constexpr double kDefaultAirDrag = 0.002;     // b, кг/с на точку (вязкое сопротивление)

constexpr double kMinStiffness = 10.0;
constexpr double kMaxStiffness = 1500.0;
constexpr double kMinTimeStep = 0.0001;
constexpr double kMaxTimeStep = 0.005;

// Тарелка
constexpr double kPlateHalfSize = 0.13;      // полуширина тарелки, м
constexpr double kPlateThickness = 0.015;    // толщина, м
constexpr double kPlateRestHeight = 0.015;   // высота верхней грани над полом, м
constexpr double kPlateMaxOffset = 0.09;     // насколько тарелка может уехать вбок, м

constexpr double kShiftDistance = 0.04;      // толчок вбок, м
constexpr double kShiftDuration = 0.08;      // за сколько, с (пиковое ускорение ≈ 3g)
constexpr double kHopHeight = 0.025;         // подброс вверх, м
constexpr double kHopDuration = 0.12;        // с
constexpr double kVibrationAmplitude = 0.004;  // вибрация по X, м
constexpr double kDefaultVibrationHz = 6.0;    // Гц

// Контакт
constexpr double kRestitution = 0.0;   // e: точки не отскакивают сами (отскок даёт упругость тела)
constexpr double kAdhesionMaxForce = 1.5;   // сила отрыва прилипшей точки от тарелки, Н

// Шар (усложнение «столкновение со сферой»): твёрдый шар падает на желе.
// Шар не вращается; импульс между ним и точками желе передаётся в обе стороны.
constexpr double kSphereRadius = 0.03;        // R, м
constexpr double kDefaultSphereMass = 0.3;    // m_ш, кг (стеклянный шар такого размера)
constexpr double kMinSphereMass = 0.05;
constexpr double kMaxSphereMass = 0.5;     // тяжелее шар продавливает сетку 6×6×6 насквозь
constexpr double kSphereSkin = 0.002;         // запас, чтобы грани желе между точками не входили в шар, м
constexpr double kMaxSphereOffset = 0.05;     // смещение шара от центра желе по X, м
constexpr double kSphereDropGap = 0.12;       // от низа шара до верха желе при старте, м

// Самостолкновения: две точки, не связанные пружиной, не подходят ближе r.
// В покое такие точки отстоят минимум на √5 шага решётки (45 мм), так что в покое сила не действует.
constexpr double kSelfCollisionRadius = 0.012;  // r, м (0,6 шага решётки)
constexpr int    kSelfHashSize = 1024;          // корзин в пространственном хеше

// Сцены
constexpr double kDropHeight = 0.30;         // высота нижней грани при падении, м
constexpr double kDefaultPullForce = 5.0;    // сила растяжения, Н

// Мышь
constexpr double kGrabStiffness = 150.0;     // Н/м на одну точку захвата
constexpr double kGrabDampingRatio = 0.3;
constexpr double kGrabRadiusInCells = 1.5;   // радиус «щипка» в шагах решётки
constexpr double kGrabMaxForce = 0.6;        // предел силы на точку, Н (чтобы рывком не швырять желе)

// Защита от разлёта
constexpr double kExplodeDistance = 50.0;    // м - точка улетела ⇒ симуляция неустойчива
constexpr int    kMaxSubstepsPerFrame = 400; // не даём кадру «утонуть» в подшагах

}  // namespace cfg

// Метод численного интегрирования.
enum class Integrator {
    SemiImplicitEuler,  // v += a·Δt;  x += v_new·Δt  (симплектический, основной)
    ExplicitEuler       // x += v_old·Δt; v += a·Δt   (для сравнения - неустойчив)
};

// Параметры, которые пользователь меняет «на лету».
struct PhysicsParams {
    double stiffness = cfg::kDefaultStiffness;
    double dampingRatio = cfg::kDefaultDampingRatio;
    double timeStep = cfg::kDefaultTimeStep;
    double friction = cfg::kDefaultFriction;
    double volumeStiffness = cfg::kDefaultVolumeStiffness;
    double airDrag = cfg::kDefaultAirDrag;
    bool   volumePreservation = true;
    bool   adhesion = true;            // нижний слой «прилип» к тарелке
    bool   selfCollision = true;       // точки желе не проходят друг сквозь друга
    Integrator integrator = Integrator::SemiImplicitEuler;
};
