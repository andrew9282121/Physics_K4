// Platform.h: тарелка, на которой стоит желе. Кинематическое тело:
// её движение задано формулами (толчки, подброс, вибрация), а не силами.
#pragma once

#include <vector>

#include "Vec3.h"

class Platform {
public:
    void reset(const Vec3& restTopCenter, double halfSize, double thickness);

    // Запуск движений (time - текущее время симуляции).
    void shift(double time, int direction);   // резкий сдвиг влево (-1) / вправо (+1)
    void hop(double time);                    // подброс вверх и обратно
    void setVibration(bool enabled, double frequencyHz, double time);

    // Вычисляет положение/скорость/ускорение верхней грани в момент time.
    void update(double time);

    const Vec3& position() const { return pos_; }      // центр верхней грани, м
    const Vec3& velocity() const { return vel_; }      // м/с
    const Vec3& acceleration() const { return acc_; }  // м/с²
    double halfSize() const { return halfSize_; }
    double thickness() const { return thickness_; }
    bool vibrating() const { return vibrating_; }
    double vibrationHz() const { return vibrationHz_; }
    // Лежит ли точка (x, z) над тарелкой.
    bool coversXZ(const Vec3& p) const;

private:
    struct Pulse {
        enum class Kind { Shift, Hop } kind;
        double start;      // с
        double duration;   // с
        double amplitude;  // м (со знаком для сдвига)
    };
    bool busy(Pulse::Kind kind) const;  // идёт ли сейчас движение этого вида

    Vec3 restTop_;
    Vec3 pos_, vel_, acc_;
    double halfSize_ = 0.0;
    double thickness_ = 0.0;
    double settledOffsetX_ = 0.0;   // накопленный сдвиг от завершённых толчков
    std::vector<Pulse> pulses_;
    bool vibrating_ = false;
    double vibrationHz_ = 0.0;
    double vibrationStart_ = 0.0;
};
