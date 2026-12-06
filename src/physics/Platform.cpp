// Platform.cpp: кинематика тарелки.
//
// Сдвиг:  x(τ) = A·(1 − cos(πτ/T))/2,   τ ∈ [0, T]   - плавный разгон и торможение
// Подброс: y(τ) = H·(1 − cos(2πτ/T))/2, τ ∈ [0, T]   - вверх и обратно
// Вибрация: x(t) = A_v·sin(2πf·t)
// Скорость и ускорение берутся как аналитические производные этих формул.
#include "Platform.h"

#include <cmath>

#include "Config.h"

namespace {
constexpr double kPi = 3.14159265358979323846;
}

void Platform::reset(const Vec3& restTopCenter, double halfSize, double thickness) {
    restTop_ = restTopCenter;
    pos_ = restTopCenter;
    vel_ = Vec3();
    acc_ = Vec3();
    halfSize_ = halfSize;
    thickness_ = thickness;
    settledOffsetX_ = 0.0;
    pulses_.clear();
    vibrating_ = false;
}

bool Platform::busy(Pulse::Kind kind) const {
    for (const Pulse& p : pulses_)
        if (p.kind == kind) return true;
    return false;
}

void Platform::shift(double time, int direction) {
    // пока идёт прошлый толчок, новый не запускаем, иначе ускорения складываются
    if (busy(Pulse::Kind::Shift)) return;
    // Куда тарелка приедет после всех уже запущенных сдвигов.
    double finalOffset = settledOffsetX_;
    for (const Pulse& p : pulses_) {
        if (p.kind == Pulse::Kind::Shift) finalOffset += p.amplitude;
    }
    double amplitude = direction * cfg::kShiftDistance;
    if (std::fabs(finalOffset + amplitude) > cfg::kPlateMaxOffset) {
        amplitude = -amplitude;  // упёрлись в край стола - толкаем в другую сторону
    }
    pulses_.push_back({Pulse::Kind::Shift, time, cfg::kShiftDuration, amplitude});
}

void Platform::hop(double time) {
    if (busy(Pulse::Kind::Hop)) return;
    pulses_.push_back({Pulse::Kind::Hop, time, cfg::kHopDuration, cfg::kHopHeight});
}

void Platform::setVibration(bool enabled, double frequencyHz, double time) {
    if (enabled && !vibrating_) vibrationStart_ = time;
    vibrating_ = enabled;
    vibrationHz_ = frequencyHz;
}

void Platform::update(double time) {
    Vec3 offset(settledOffsetX_, 0.0, 0.0);
    Vec3 velocity, acceleration;

    for (auto it = pulses_.begin(); it != pulses_.end();) {
        const double tau = time - it->start;
        if (tau >= it->duration) {  // движение закончилось
            if (it->kind == Pulse::Kind::Shift) {
                settledOffsetX_ += it->amplitude;
                offset.x += it->amplitude;
            }
            it = pulses_.erase(it);
            continue;
        }
        if (tau > 0.0) {
            const double T = it->duration;
            const double A = it->amplitude;
            if (it->kind == Pulse::Kind::Shift) {
                const double w = kPi / T;
                offset.x += A * (1.0 - std::cos(w * tau)) * 0.5;
                velocity.x += A * w * 0.5 * std::sin(w * tau);
                acceleration.x += A * w * w * 0.5 * std::cos(w * tau);
            } else {
                const double w = 2.0 * kPi / T;
                offset.y += A * (1.0 - std::cos(w * tau)) * 0.5;
                velocity.y += A * w * 0.5 * std::sin(w * tau);
                acceleration.y += A * w * w * 0.5 * std::cos(w * tau);
            }
        }
        ++it;
    }

    if (vibrating_) {
        const double w = 2.0 * kPi * vibrationHz_;
        const double t = time - vibrationStart_;
        offset.x += cfg::kVibrationAmplitude * std::sin(w * t);
        velocity.x += cfg::kVibrationAmplitude * w * std::cos(w * t);
        acceleration.x -= cfg::kVibrationAmplitude * w * w * std::sin(w * t);
    }

    pos_ = restTop_ + offset;
    vel_ = velocity;
    acc_ = acceleration;
}

bool Platform::coversXZ(const Vec3& p) const {
    return std::fabs(p.x - pos_.x) <= halfSize_ && std::fabs(p.z - pos_.z) <= halfSize_;
}
