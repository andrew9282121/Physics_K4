// Camera.h: орбитальная камера и перспективная проекция 3D → экран.
// Рисуем сами, без OpenGL: SFML умеет только 2D, а 3D-точки мы проецируем вручную.
#pragma once

#include <SFML/Graphics/Rect.hpp>
#include <SFML/System/Vector2.hpp>

#include "physics/Vec3.h"

class Camera {
public:
    void setViewport(const sf::FloatRect& rect) { viewport_ = rect; update(); }
    const sf::FloatRect& viewport() const { return viewport_; }

    void orbit(double dYaw, double dPitch);
    void zoom(double factor);
    void update();

    // Проекция: true, если точка перед камерой. depth - расстояние вдоль взгляда.
    bool project(const Vec3& p, sf::Vector2f& screen, double& depth) const;
    // Обратная проекция: точка на глубине depth под пикселем (sx, sy).
    Vec3 unproject(float sx, float sy, double depth) const;

    const Vec3& eye() const { return eye_; }
    const Vec3& forward() const { return forward_; }

private:
    double yaw_ = 0.65;       // рад, поворот вокруг вертикали
    double pitch_ = 0.42;     // рад, наклон вниз
    double distance_ = 0.48;  // м
    double fovY_ = 0.80;      // рад (≈ 46°)
    Vec3 target_{0.0, 0.055, 0.0};

    sf::FloatRect viewport_;
    Vec3 eye_, forward_, right_, up_;
    double focal_ = 1.0;      // фокусное расстояние в пикселях
};
