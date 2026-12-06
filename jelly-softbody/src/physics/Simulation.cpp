// Simulation.cpp: силы, интегрирование, контакты.
//
// На каждую точку i действует:
//   F_i = m·g  − b·v_i                         (тяжесть + вязкое демпфирование «о воздух»)
//       + Σ [k·(L − L0) + c·(Δv·n)]·n          (пружины Гука + демпфер вдоль пружины)
//       + p·A/3                                (давление, сохраняющее объём)
//       + внешние силы (растяжение, мышь)
// Контакты с тарелкой, полом и шаром - на уровне скоростей, с трением Кулона.
// Интегрирование - полуявный (симплектический, Эйлера-Кромера) метод Эйлера:
//   v(t+Δt) = v(t) + F/m·Δt;   x(t+Δt) = x(t) + v(t+Δt)·Δt
#include "Simulation.h"

#include <algorithm>
#include <cmath>

namespace {
const Vec3 kGravityVec(0.0, -cfg::kGravity, 0.0);
}

Simulation::Simulation() { reset(Scene::Plate); }

void Simulation::reset(Scene scene) {
    scene_ = scene;
    time_ = 0.0;
    accumulator_ = 0.0;
    exploded_ = false;
    pullActive_ = false;
    pullDir_ = Vec3(0.0, 1.0, 0.0);
    endGrab();
    maxSpherePenetration_ = 0.0;

    platform_.reset(Vec3(0.0, cfg::kPlateRestHeight, 0.0), cfg::kPlateHalfSize,
                    cfg::kPlateThickness);
    platform_.update(0.0);

    Vec3 bottomCenter = platform_.position();
    clampBottom_ = false;
    switch (scene) {
        case Scene::Plate:
            params_.adhesion = true;
            break;
        case Scene::Drop:
            params_.adhesion = false;
            bottomCenter.y += cfg::kDropHeight;
            break;
        case Scene::Stretch:
            clampBottom_ = true;
            break;
        case Scene::Sphere:
            params_.adhesion = true;
            break;
    }
    body_.build(cfg::kGridN, cfg::kCubeSize, cfg::kJellyDensity, bottomCenter);

    // Пары, связанные пружиной, друг с другом не сталкиваются: их держит сама пружина.
    const std::size_t count = body_.nodes().size();
    connected_.assign(count * count, 0);
    for (const Spring& sp : body_.springs()) {
        connected_[sp.a * count + sp.b] = connected_[sp.b * count + sp.a] = 1;
    }
    hashHead_.assign(cfg::kSelfHashSize, -1);
    hashNext_.assign(count, -1);
    visitStamp_.assign(count, -1);
    selfContacts_ = totalSelfContacts_ = 0;

    // Шар висит над центром желе (со смещением по X) и стоит на месте.
    spherePos_ = bottomCenter + Vec3(sphereOffset_, cfg::kCubeSize + cfg::kSphereDropGap +
                                                        cfg::kSphereRadius, 0.0);
    sphereVel_ = Vec3();

    // Нижний слой, стоящий на тарелке, сразу закрепляем (прилипание или зажим).
    if (clampBottom_ || (params_.adhesion && scene != Scene::Drop)) {
        for (Node& node : body_.nodes()) {
            if (node.j == 0) {
                node.pinned = true;
                node.pinOffset = node.x - platform_.position();
            }
        }
    }
}

int Simulation::advance(double frameTime) {
    if (exploded_) return 0;
    accumulator_ += frameTime;
    const double dt = params_.timeStep;
    int steps = 0;
    while (accumulator_ >= dt && steps < cfg::kMaxSubstepsPerFrame && !exploded_) {
        step();
        accumulator_ -= dt;
        ++steps;
    }
    if (steps >= cfg::kMaxSubstepsPerFrame) accumulator_ = 0.0;  // не копим долг
    return steps;
}

void Simulation::step() {
    if (exploded_) return;
    const double dt = params_.timeStep;

    computeForces();
    updateAdhesion();
    integrate(dt);

    time_ += dt;
    platform_.update(time_);
    applyPins();
    if (params_.selfCollision) handleSelfCollisions();
    handleContacts();

    for (const Node& node : body_.nodes()) {
        if (!isFinite(node.x) || node.x.length() > cfg::kExplodeDistance ||
            (hasSphere() && !isFinite(spherePos_))) {
            exploded_ = true;
            break;
        }
    }
}

double Simulation::springDamping(const Spring& s) const {
    // c = ζ·2·√(k·m_пр) - ζ = 1 даёт критическое затухание для пары точек.
    const auto& nodes = body_.nodes();
    const double ma = nodes[s.a].mass, mb = nodes[s.b].mass;
    const double reducedMass = ma * mb / (ma + mb);
    const double k = params_.stiffness * s.stiffnessScale;
    return params_.dampingRatio * 2.0 * std::sqrt(k * reducedMass);
}

void Simulation::computeForces() {
    auto& nodes = body_.nodes();
    for (Node& node : nodes) {
        node.f = kGravityVec * node.mass - node.v * params_.airDrag;
    }
    addSpringForces();
    if (params_.volumePreservation) addVolumeForces();

    // Сцена «растяжение»: сила F равномерно на все точки верхнего слоя.
    if (scene_ == Scene::Stretch && pullActive_) {
        const int n = body_.gridN();
        const double perNode = pullForce_ / (n * n);
        for (Node& node : nodes) {
            if (node.j == n - 1) node.f += pullDir_ * perNode;
        }
    }

    // Мышь: каждая захваченная точка тянется пружиной к своей цели.
    for (const GrabLink& link : grabNodes_) {
        Node& node = nodes[link.node];
        const double c = cfg::kGrabDampingRatio * 2.0 * std::sqrt(cfg::kGrabStiffness * node.mass);
        Vec3 pull = (grabTarget_ + link.offset - node.x) * cfg::kGrabStiffness;
        const double len = pull.length();
        if (len > cfg::kGrabMaxForce) pull = pull * (cfg::kGrabMaxForce / len);
        node.f += pull - node.v * c;
    }
}

void Simulation::addSpringForces() {
    auto& nodes = body_.nodes();
    for (const Spring& s : body_.springs()) {
        Node& a = nodes[s.a];
        Node& b = nodes[s.b];
        const Vec3 d = b.x - a.x;
        const double length = d.length();
        if (length < 1e-9) continue;  // вырожденный случай: точки совпали
        const Vec3 dir = d / length;
        const double k = params_.stiffness * s.stiffnessScale;
        const double springForce = k * (length - s.restLength);          // закон Гука
        const double dampForce = springDamping(s) * (b.v - a.v).dot(dir);  // вязкость
        const Vec3 force = dir * (springForce + dampForce);
        a.f += force;
        b.f -= force;
    }
}

void Simulation::addVolumeForces() {
    // Давление p = K_V·(V0 − V)/V0 действует по нормали к каждой грани поверхности.
    const double volume = body_.computeVolume();
    const double pressure = params_.volumeStiffness * (body_.restVolume() - volume) /
                            body_.restVolume();
    auto& nodes = body_.nodes();
    for (const Triangle& t : body_.surface()) {
        const Vec3 areaVec = (nodes[t.b].x - nodes[t.a].x).cross(nodes[t.c].x - nodes[t.a].x) * 0.5;
        const Vec3 force = areaVec * (pressure / 3.0);
        nodes[t.a].f += force;
        nodes[t.b].f += force;
        nodes[t.c].f += force;
    }
}

void Simulation::updateAdhesion() {
    if (clampBottom_) return;  // в сцене растяжения низ зажат, а не приклеен
    const Vec3& plateAcc = platform_.acceleration();
    for (Node& node : body_.nodes()) {
        if (!node.pinned) continue;
        if (!params_.adhesion) {
            node.pinned = false;
            continue;
        }
        // Реакция тарелки, нужная чтобы точка двигалась вместе с ней: R = m·a_т − F.
        const Vec3 reaction = plateAcc * node.mass - node.f;
        if (reaction.y < -cfg::kAdhesionMaxForce) node.pinned = false;  // оторвали
    }
}

void Simulation::integrate(double dt) {
    if (hasSphere()) {  // шар: та же схема, на него действует только тяжесть
        sphereVel_ += kGravityVec * dt;
        spherePos_ += sphereVel_ * dt;
    }
    for (Node& node : body_.nodes()) {
        if (node.pinned) continue;
        const Vec3 acc = node.f / node.mass;
        if (params_.integrator == Integrator::SemiImplicitEuler) {
            node.v += acc * dt;
            node.x += node.v * dt;
        } else {
            node.x += node.v * dt;
            node.v += acc * dt;
        }
    }
}

void Simulation::applyPins() {
    for (Node& node : body_.nodes()) {
        if (!node.pinned) continue;
        node.x = platform_.position() + node.pinOffset;
        node.v = platform_.velocity();
    }
}

void Simulation::resolveContact(Node& node, const Vec3& n, const Vec3& surfaceVel) const {
    // Контакт на уровне скоростей: убираем скорость «в поверхность» (вдоль −n),
    // касательную уменьшаем по закону Кулона (|Δv_t| ≤ μ·Δv_n).
    Vec3 rel = node.v - surfaceVel;
    const double vn = rel.dot(n);
    if (vn < 0.0) {
        const double normalImpulse = -vn * (1.0 + cfg::kRestitution);
        Vec3 tangential = rel - n * vn;
        const double vt = tangential.length();
        const double maxFriction = params_.friction * normalImpulse;
        if (vt <= maxFriction) {
            tangential = Vec3();  // трение покоя: не скользит
        } else {
            tangential *= (1.0 - maxFriction / vt);  // трение скольжения
        }
        rel = tangential - n * (cfg::kRestitution * vn);
    }
    node.v = rel + surfaceVel;
}

void Simulation::handleContacts() {
    const Vec3 up(0.0, 1.0, 0.0);
    const double plateTop = platform_.position().y;
    const double plateBottom = plateTop - platform_.thickness() - body_.cellSize();
    for (Node& node : body_.nodes()) {
        if (node.pinned) continue;
        if (platform_.coversXZ(node.x) && node.x.y < plateTop && node.x.y > plateBottom) {
            node.x.y = plateTop;
            resolveContact(node, up, platform_.velocity());
            if (params_.adhesion && !clampBottom_ && node.j == 0) {  // прилипло
                node.pinned = true;
                node.pinOffset = node.x - platform_.position();
                node.v = platform_.velocity();
            }
        } else if (node.x.y < 0.0) {
            node.x.y = 0.0;
            resolveContact(node, up, Vec3());  // пол
        }
    }
    if (hasSphere()) handleSphereContacts();
}

void Simulation::handleSphereContacts() {
    // 1. Шар и точки желе. Точку, попавшую внутрь, выталкиваем на поверхность шара
    //    и гасим её скорость «в шар». Изменение импульса точки m·Δv отдаём шару
    //    с обратным знаком (третий закон Ньютона), поэтому суммарный импульс сохраняется.
    const double contactRadius = cfg::kSphereRadius + cfg::kSphereSkin;
    for (Node& node : body_.nodes()) {
        const Vec3 d = node.x - spherePos_;
        const double dist = d.length();
        if (dist >= contactRadius || dist < 1e-9) continue;
        maxSpherePenetration_ = std::max(maxSpherePenetration_, contactRadius - dist);
        const Vec3 n = d / dist;  // нормаль от центра шара к точке
        if (node.pinned) {
            // прилипшая точка неподвижна относительно тарелки: двигаем шар, а не её
            spherePos_ -= n * (contactRadius - dist);
            const double vn = (sphereVel_ - node.v).dot(n);
            if (vn > 0.0) sphereVel_ -= n * vn;
            continue;
        }
        // раздвигаем пропорционально обратным массам: лёгкая точка уходит почти целиком
        const double wNode = 1.0 / node.mass, wBall = 1.0 / sphereMass_;
        const double push = contactRadius - dist;
        node.x += n * (push * wNode / (wNode + wBall));
        spherePos_ -= n * (push * wBall / (wNode + wBall));
        const Vec3 before = node.v;
        resolveContact(node, n, sphereVel_);
        sphereVel_ -= (node.v - before) * (node.mass / sphereMass_);
    }

    // 2. Шар и тарелка (или пол). Удар неупругий, по касательной трение Кулона.
    const double R = cfg::kSphereRadius;
    const bool overPlate = platform_.coversXZ(spherePos_);
    const double floorY = overPlate ? platform_.position().y : 0.0;
    if (spherePos_.y - R < floorY) {
        spherePos_.y = floorY + R;
        const Vec3 surfaceVel = overPlate ? platform_.velocity() : Vec3();
        Vec3 rel = sphereVel_ - surfaceVel;
        if (rel.y < 0.0) {
            const double normalImpulse = -rel.y;
            Vec3 tangential(rel.x, 0.0, rel.z);
            const double vt = tangential.length();
            const double maxFriction = params_.friction * normalImpulse;
            tangential = vt <= maxFriction ? Vec3() : tangential * (1.0 - maxFriction / vt);
            rel = tangential;
        }
        sphereVel_ = rel + surfaceVel;
    }
}

void Simulation::handleSelfCollisions() {
    // Точки, не связанные пружиной, ведут себя как шарики радиуса r/2: если подошли
    // ближе r, раздвигаем их поровну и гасим скорость сближения (неупругий удар).
    // Импульс пары при этом не меняется: m·Δv_a = −m·Δv_b.
    // Чтобы не проверять все 23 000 пар, кладём точки в пространственный хеш с ячейкой r
    // и сравниваем точку только с соседями из 27 ближайших ячеек.
    auto& nodes = body_.nodes();
    const int count = static_cast<int>(nodes.size());
    const double r = cfg::kSelfCollisionRadius;
    auto cellOf = [r](double v) { return static_cast<int>(std::floor(v / r)); };
    auto bucket = [](int ix, int iy, int iz) {
        const unsigned h = static_cast<unsigned>(ix) * 73856093u ^ static_cast<unsigned>(iy) * 19349663u ^
                           static_cast<unsigned>(iz) * 83492791u;
        return static_cast<int>(h % cfg::kSelfHashSize);
    };

    std::fill(hashHead_.begin(), hashHead_.end(), -1);
    std::fill(visitStamp_.begin(), visitStamp_.end(), -1);
    for (int a = 0; a < count; ++a) {
        const Vec3& x = nodes[a].x;
        const int b = bucket(cellOf(x.x), cellOf(x.y), cellOf(x.z));
        hashNext_[a] = hashHead_[b];
        hashHead_[b] = a;
    }

    selfContacts_ = 0;
    for (int a = 0; a < count; ++a) {
        const Vec3 xa = nodes[a].x;
        const int cx = cellOf(xa.x), cy = cellOf(xa.y), cz = cellOf(xa.z);
        for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
            for (int b = hashHead_[bucket(cx + dx, cy + dy, cz + dz)]; b >= 0; b = hashNext_[b]) {
                if (b <= a || visitStamp_[b] == a || connected(a, b)) continue;
                visitStamp_[b] = a;  // разные ячейки могут попасть в одну корзину
                Node& na = nodes[a];
                Node& nb = nodes[b];
                if (na.pinned && nb.pinned) continue;
                const Vec3 d = nb.x - na.x;
                const double dist = d.length();
                if (dist >= r || dist < 1e-12) continue;
                ++selfContacts_;
                const Vec3 n = d / dist;  // от a к b
                // доли сдвига: закреплённая точка не двигается, иначе поровну (массы равны)
                const double wa = na.pinned ? 0.0 : 1.0 / na.mass;
                const double wb = nb.pinned ? 0.0 : 1.0 / nb.mass;
                const double push = (r - dist) / (wa + wb);
                na.x -= n * (push * wa);
                nb.x += n * (push * wb);
                const double vn = (nb.v - na.v).dot(n);  // < 0: сближаются
                if (vn < 0.0) {
                    const double impulse = -vn / (wa + wb);
                    na.v -= n * (impulse * wa);
                    nb.v += n * (impulse * wb);
                }
            }
        }
    }
    totalSelfContacts_ += selfContacts_;
}

void Simulation::beginGrab(int nodeIndex, const Vec3& target) {
    grabNodes_.clear();
    grabNode_ = nodeIndex;
    grabTarget_ = target;
    const auto& nodes = body_.nodes();
    const Node& center = nodes[nodeIndex];
    const double radius = cfg::kGrabRadiusInCells * body_.cellSize();
    for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
        if ((nodes[i].restPos - center.restPos).length() <= radius) {
            grabNodes_.push_back({i, nodes[i].x - center.x});
        }
    }
}

double Simulation::springStrain(const Spring& s) const {
    const auto& nodes = body_.nodes();
    return ((nodes[s.b].x - nodes[s.a].x).length() - s.restLength) / s.restLength;
}

Diagnostics Simulation::diagnostics() const {
    Diagnostics d;
    d.time = time_;
    d.exploded = exploded_;
    const auto& nodes = body_.nodes();
    const int n = body_.gridN();
    Vec3 top, bottom;
    int topCount = 0, bottomCount = 0;
    for (const Node& node : nodes) {
        d.kinetic += 0.5 * node.mass * node.v.lengthSq();
        d.gravity += node.mass * cfg::kGravity * node.x.y;
        if (node.pinned) ++d.pinnedCount;
        if (node.j == n - 1) { top += node.x; ++topCount; }
        if (node.j == 0) { bottom += node.x; ++bottomCount; }
    }
    for (const Spring& s : body_.springs()) {
        const double stretch = (nodes[s.b].x - nodes[s.a].x).length() - s.restLength;
        d.elastic += 0.5 * params_.stiffness * s.stiffnessScale * stretch * stretch;
    }
    d.selfContacts = selfContacts_;
    if (hasSphere()) {
        // энергия шара входит в общий баланс
        d.kinetic += 0.5 * sphereMass_ * sphereVel_.lengthSq();
        d.gravity += sphereMass_ * cfg::kGravity * spherePos_.y;
        d.sphereSpeed = sphereVel_.length();
        d.sphereGap = spherePos_.y - cfg::kSphereRadius - platform_.position().y;
        const double near = cfg::kSphereRadius + cfg::kSphereSkin + 1e-4;
        for (const Node& node : nodes) {
            if ((node.x - spherePos_).length() <= near) ++d.sphereContacts;
        }
    }
    top = top / topCount;
    bottom = bottom / bottomCount;
    // расстояние между слоями, а не разность y: верно и когда куб лежит на боку
    d.height = (top - bottom).length();
    d.shearOffset = top.x - bottom.x;
    d.bottomY = bottom.y;
    const double volume = body_.computeVolume();
    d.volumeRatio = volume / body_.restVolume();
    // энергия давления E_V = K_V·(V − V0)²/(2·V0)
    if (params_.volumePreservation) {
        const double dv = volume - body_.restVolume();
        d.volumeEnergy = 0.5 * params_.volumeStiffness * dv * dv / body_.restVolume();
        d.elastic += d.volumeEnergy;
    }
    const double nodeMass = nodes.front().mass;
    d.omegaMax = std::sqrt(2.0 * body_.maxNodeStiffnessSum(params_.stiffness) / nodeMass);
    d.stabilityNumber = d.omegaMax * params_.timeStep;
    return d;
}
