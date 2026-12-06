// SoftBody.h: мягкое тело «массы + пружины» (желейный куб).
#pragma once

#include <vector>

#include "Vec3.h"

enum class SpringType { Structural, Shear, Bend };

struct Node {
    Vec3 x;            // положение, м
    Vec3 v;            // скорость, м/с
    Vec3 f;            // накопленная сила за шаг, Н
    Vec3 restPos;      // положение в недеформированном кубе (относительно центра низа)
    double mass = 0.0; // кг
    bool pinned = false;   // точка движется вместе с тарелкой (прилипание/закрепление)
    Vec3 pinOffset;        // смещение закреплённой точки относительно центра тарелки
    int i = 0, j = 0, k = 0;  // индексы в решётке (j - по вертикали)
};

struct Spring {
    int a = 0;
    int b = 0;
    double restLength = 0.0;   // L0, м
    double stiffnessScale = 1.0;  // доля от основной k (1 / 0.7 / 0.3)
    SpringType type = SpringType::Structural;
};

struct Triangle {
    int a = 0, b = 0, c = 0;   // обход против часовой стрелки при взгляде снаружи
};

class SoftBody {
public:
    // Строит куб n×n×n со стороной size; bottomCenter - центр нижней грани.
    void build(int n, double size, double density, const Vec3& bottomCenter);

    int gridN() const { return n_; }
    double cellSize() const { return cell_; }
    double totalMass() const { return totalMass_; }
    double restVolume() const { return restVolume_; }
    int index(int i, int j, int k) const { return (i * n_ + j) * n_ + k; }

    std::vector<Node>& nodes() { return nodes_; }
    const std::vector<Node>& nodes() const { return nodes_; }
    const std::vector<Spring>& springs() const { return springs_; }
    const std::vector<Triangle>& surface() const { return surface_; }
    // Треугольники верхней грани - для отрисовки тени.
    const std::vector<Triangle>& topFace() const { return topFace_; }

    // Объём по замкнутой поверхности (теорема Гаусса-Остроградского), м³.
    double computeVolume() const;
    Vec3 centerOfMass() const;
    // Сумма жёсткостей пружин, сходящихся в узле, - для оценки устойчивости.
    double maxNodeStiffnessSum(double baseStiffness) const;

private:
    void addSpring(int a, int b, SpringType type, double scale);
    void buildSprings();
    void buildSurface();

    int n_ = 0;
    double cell_ = 0.0;
    double totalMass_ = 0.0;
    double restVolume_ = 0.0;
    std::vector<Node> nodes_;
    std::vector<Spring> springs_;
    std::vector<Triangle> surface_;
    std::vector<Triangle> topFace_;
};
