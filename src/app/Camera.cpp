// Camera.cpp
#include "Camera.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kMinPitch = 0.08;   // не даём камере уйти под пол
constexpr double kMaxPitch = 1.45;
constexpr double kMinDistance = 0.18;
constexpr double kMaxDistance = 1.5;
constexpr double kNearPlane = 0.02;
}

void Camera::orbit(double dYaw, double dPitch) {
    yaw_ += dYaw;
    pitch_ = std::min(kMaxPitch, std::max(kMinPitch, pitch_ + dPitch));
    update();
}

void Camera::zoom(double factor) {
    distance_ = std::min(kMaxDistance, std::max(kMinDistance, distance_ * factor));
    update();
}

void Camera::update() {
    eye_ = target_ + Vec3(std::cos(pitch_) * std::sin(yaw_), std::sin(pitch_),
                          std::cos(pitch_) * std::cos(yaw_)) * distance_;
    forward_ = (target_ - eye_).normalized();
    right_ = forward_.cross(Vec3(0.0, 1.0, 0.0)).normalized();
    up_ = right_.cross(forward_);
    focal_ = viewport_.height * 0.5 / std::tan(fovY_ * 0.5);
}

bool Camera::project(const Vec3& p, sf::Vector2f& screen, double& depth) const {
    const Vec3 d = p - eye_;
    depth = d.dot(forward_);
    if (depth < kNearPlane) return false;
    const double cx = viewport_.left + viewport_.width * 0.5;
    const double cy = viewport_.top + viewport_.height * 0.5;
    screen.x = static_cast<float>(cx + focal_ * d.dot(right_) / depth);
    screen.y = static_cast<float>(cy - focal_ * d.dot(up_) / depth);
    return true;
}

Vec3 Camera::unproject(float sx, float sy, double depth) const {
    const double cx = viewport_.left + viewport_.width * 0.5;
    const double cy = viewport_.top + viewport_.height * 0.5;
    const double px = (sx - cx) * depth / focal_;
    const double py = -(sy - cy) * depth / focal_;
    return eye_ + forward_ * depth + right_ * px + up_ * py;
}
