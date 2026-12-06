// SoftBody.cpp: построение решётки масс, пружин и поверхности куба.
#include "SoftBody.h"

#include <algorithm>
#include <cstdlib>

#include "Config.h"

void SoftBody::build(int n, double size, double density, const Vec3& bottomCenter) {
    n_ = n;
    cell_ = size / (n - 1);
    totalMass_ = density * size * size * size;
    const double nodeMass = totalMass_ / (n * n * n);  // масса поровну на все точки

    nodes_.assign(n * n * n, Node{});
    const double half = size * 0.5;
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            for (int k = 0; k < n; ++k) {
                Node& node = nodes_[index(i, j, k)];
                node.restPos = Vec3(i * cell_ - half, j * cell_, k * cell_ - half);
                node.x = bottomCenter + node.restPos;
                node.v = Vec3();
                node.mass = nodeMass;
                node.i = i;
                node.j = j;
                node.k = k;
            }
        }
    }
    buildSprings();
    buildSurface();
    restVolume_ = computeVolume();
}

void SoftBody::addSpring(int a, int b, SpringType type, double scale) {
    Spring s;
    s.a = a;
    s.b = b;
    s.restLength = (nodes_[b].restPos - nodes_[a].restPos).length();
    s.stiffnessScale = scale;
    s.type = type;
    springs_.push_back(s);
}

void SoftBody::buildSprings() {
    springs_.clear();
    struct Offset { int di, dj, dk; SpringType type; double scale; };
    // Берём только «положительные» направления, чтобы каждая пружина была одна.
    const Offset offsets[] = {
        // Структурные - вдоль рёбер ячеек: сопротивляются растяжению/сжатию.
        {1, 0, 0, SpringType::Structural, 1.0},
        {0, 1, 0, SpringType::Structural, 1.0},
        {0, 0, 1, SpringType::Structural, 1.0},
        // Сдвиговые - диагонали граней и объёмные диагонали ячейки.
        {1, 1, 0, SpringType::Shear, cfg::kShearStiffnessRatio},
        {1, -1, 0, SpringType::Shear, cfg::kShearStiffnessRatio},
        {1, 0, 1, SpringType::Shear, cfg::kShearStiffnessRatio},
        {1, 0, -1, SpringType::Shear, cfg::kShearStiffnessRatio},
        {0, 1, 1, SpringType::Shear, cfg::kShearStiffnessRatio},
        {0, 1, -1, SpringType::Shear, cfg::kShearStiffnessRatio},
        {1, 1, 1, SpringType::Shear, cfg::kShearStiffnessRatio},
        {1, 1, -1, SpringType::Shear, cfg::kShearStiffnessRatio},
        {1, -1, 1, SpringType::Shear, cfg::kShearStiffnessRatio},
        {1, -1, -1, SpringType::Shear, cfg::kShearStiffnessRatio},
        // Изгибные - через одну точку: не дают слоям «складываться».
        {2, 0, 0, SpringType::Bend, cfg::kBendStiffnessRatio},
        {0, 2, 0, SpringType::Bend, cfg::kBendStiffnessRatio},
        {0, 0, 2, SpringType::Bend, cfg::kBendStiffnessRatio},
    };
    for (int i = 0; i < n_; ++i) {
        for (int j = 0; j < n_; ++j) {
            for (int k = 0; k < n_; ++k) {
                for (const Offset& o : offsets) {
                    const int ni = i + o.di, nj = j + o.dj, nk = k + o.dk;
                    if (ni < 0 || nj < 0 || nk < 0 || ni >= n_ || nj >= n_ || nk >= n_) continue;
                    addSpring(index(i, j, k), index(ni, nj, nk), o.type, o.scale);
                }
            }
        }
    }
}

void SoftBody::buildSurface() {
    surface_.clear();
    topFace_.clear();
    const int last = n_ - 1;
    const Vec3 center(0.0, cell_ * last * 0.5, 0.0);

    // Добавляет квадрат (два треугольника) с нормалью наружу.
    auto addQuad = [&](int p00, int p10, int p11, int p01, bool isTop) {
        const Vec3& a = nodes_[p00].restPos;
        const Vec3& b = nodes_[p10].restPos;
        const Vec3& c = nodes_[p11].restPos;
        const Vec3 normal = (b - a).cross(c - a);
        const Vec3 quadCenter = (a + c) * 0.5;
        Triangle t1{p00, p10, p11}, t2{p00, p11, p01};
        if (normal.dot(quadCenter - center) < 0.0) {  // смотрит внутрь - разворачиваем
            std::swap(t1.b, t1.c);
            std::swap(t2.b, t2.c);
        }
        surface_.push_back(t1);
        surface_.push_back(t2);
        if (isTop) {
            topFace_.push_back(t1);
            topFace_.push_back(t2);
        }
    };

    for (int u = 0; u < last; ++u) {
        for (int w = 0; w < last; ++w) {
            // Грани X = 0 и X = last
            for (int side : {0, last}) {
                addQuad(index(side, u, w), index(side, u + 1, w), index(side, u + 1, w + 1),
                        index(side, u, w + 1), false);
            }
            // Грани Y = 0 (низ) и Y = last (верх)
            for (int side : {0, last}) {
                addQuad(index(u, side, w), index(u + 1, side, w), index(u + 1, side, w + 1),
                        index(u, side, w + 1), side == last);
            }
            // Грани Z = 0 и Z = last
            for (int side : {0, last}) {
                addQuad(index(u, w, side), index(u + 1, w, side), index(u + 1, w + 1, side),
                        index(u, w + 1, side), false);
            }
        }
    }
}

double SoftBody::computeVolume() const {
    // V = (1/6) Σ a·(b×c) по треугольникам замкнутой поверхности.
    const Vec3 origin = centerOfMass();  // сдвиг начала координат - меньше ошибок округления
    double volume = 0.0;
    for (const Triangle& t : surface_) {
        const Vec3 a = nodes_[t.a].x - origin;
        const Vec3 b = nodes_[t.b].x - origin;
        const Vec3 c = nodes_[t.c].x - origin;
        volume += a.dot(b.cross(c));
    }
    return volume / 6.0;
}

Vec3 SoftBody::centerOfMass() const {
    Vec3 sum;
    double mass = 0.0;
    for (const Node& node : nodes_) {
        sum += node.x * node.mass;
        mass += node.mass;
    }
    return mass > 0.0 ? sum / mass : Vec3();
}

double SoftBody::maxNodeStiffnessSum(double baseStiffness) const {
    std::vector<double> sum(nodes_.size(), 0.0);
    for (const Spring& s : springs_) {
        const double k = baseStiffness * s.stiffnessScale;
        sum[s.a] += k;
        sum[s.b] += k;
    }
    return sum.empty() ? 0.0 : *std::max_element(sum.begin(), sum.end());
}
