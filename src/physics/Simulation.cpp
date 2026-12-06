// Simulation.cpp: силы, интегрирование, контакты.
//
// На каждую точку i действует:
//   F_i = m·g  − b·v_i                         (тяжесть + вязкое демпфирование «о воздух»)
//       + Σ [k·(L − L0) + c·(Δv·n)]·n          (пружины Гука + демпфер вдоль пружины)
//       + p·A/3                                (давление, сохраняющее объём)
//       + внешние силы (растяжение, мышь)
// Интегрирование - полуявный (симплектический, Эйлера-Кромера) метод Эйлера:
//   v(t+Δt) = v(t) + F/m·Δt;   x(t+Δt) = x(t) + v(t+Δt)·Δt
#include "Simulation.h"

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
    }
    body_.build(cfg::kGridN, cfg::kCubeSize, cfg::kJellyDensity, bottomCenter);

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
    handleContacts();

    for (const Node& node : body_.nodes()) {
        if (!isFinite(node.x) || node.x.length() > cfg::kExplodeDistance) {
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

void Simulation::handleContacts() {
    // Контакт на уровне скоростей: убираем скорость «в поверхность»,
    // касательную уменьшаем по закону Кулона (|Δv_t| ≤ μ·Δv_n).
    auto resolve = [&](Node& node, double surfaceY, const Vec3& surfaceVel) {
        node.x.y = surfaceY;
        Vec3 rel = node.v - surfaceVel;
        if (rel.y < 0.0) {
            const double normalImpulse = -rel.y * (1.0 + cfg::kRestitution);
            rel.y = -cfg::kRestitution * rel.y;
            Vec3 tangential(rel.x, 0.0, rel.z);
            const double vt = tangential.length();
            const double maxFriction = params_.friction * normalImpulse;
            if (vt <= maxFriction) {
                tangential = Vec3();  // трение покоя - не скользит
            } else {
                tangential *= (1.0 - maxFriction / vt);  // трение скольжения
            }
            rel.x = tangential.x;
            rel.z = tangential.z;
        }
        node.v = rel + surfaceVel;
    };

    const double plateTop = platform_.position().y;
    const double plateBottom = plateTop - platform_.thickness() - body_.cellSize();
    for (Node& node : body_.nodes()) {
        if (node.pinned) continue;
        if (platform_.coversXZ(node.x) && node.x.y < plateTop && node.x.y > plateBottom) {
            resolve(node, plateTop, platform_.velocity());
            if (params_.adhesion && !clampBottom_ && node.j == 0) {  // прилипло
                node.pinned = true;
                node.pinOffset = node.x - platform_.position();
                node.v = platform_.velocity();
            }
        } else if (node.x.y < 0.0) {
            resolve(node, 0.0, Vec3());  // пол
        }
    }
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
