// Renderer.cpp: программная 3D-отрисовка через sf::VertexArray.
// Глубина решается алгоритмом художника: треугольники сортируются от дальних к ближним.
#include "Renderer.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

// Палитра
const sf::Color kSkyTop(32, 36, 48);
const sf::Color kSkyBottom(74, 82, 102);
const sf::Color kGroundA(196, 201, 210);
const sf::Color kGroundB(181, 187, 198);
const sf::Color kPlateTop(238, 240, 244);
const sf::Color kPlateSide(150, 158, 172);
const sf::Color kPlateEdge(110, 116, 130);
const sf::Color kShadow(0, 0, 0, 70);
const Vec3 kJellyColor(0.88, 0.16, 0.27);   // малиновое желе (доли RGB)
const sf::Color kSpringNeutral(235, 235, 235);
const sf::Color kSpringStretched(255, 45, 45);
const sf::Color kSpringCompressed(40, 120, 255);
const sf::Color kNodeFree(25, 25, 35);
const sf::Color kNodePinned(255, 200, 40);
const sf::Color kGrabColor(60, 220, 120);
const Vec3 kSphereColor(0.30, 0.55, 0.85);   // синий стеклянный шар

// Освещение
const Vec3 kLightDir = Vec3(0.35, 1.0, 0.45).normalized();
constexpr double kAmbient = 0.32;
constexpr double kDiffuse = 0.68;
constexpr double kSpecular = 0.55;
constexpr double kShininess = 36.0;
constexpr sf::Uint8 kJellyOpaqueAlpha = 240;
constexpr sf::Uint8 kJellyGhostAlpha = 70;

// Геометрия пола
constexpr double kGroundExtent = 0.6;   // м
constexpr double kGroundTile = 0.06;    // м
constexpr double kShadowLift = 0.0008;  // приподнимаем тень, чтобы не «мерцала»
constexpr double kStrainColorRange = 0.12;  // деформация 12 % - насыщенный цвет
constexpr float kNodeSizePx = 5.0f;
constexpr int kSphereRings = 14;     // деление шара по широте
constexpr int kSphereSegments = 24;  // и по долготе

sf::Color lerp(const sf::Color& a, const sf::Color& b, double t) {
    auto mix = [t](sf::Uint8 x, sf::Uint8 y) {
        return static_cast<sf::Uint8>(x + (y - x) * t);
    };
    return sf::Color(mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), mix(a.a, b.a));
}

sf::Uint8 toByte(double v) {
    return static_cast<sf::Uint8>(std::min(255.0, std::max(0.0, v * 255.0)));
}

struct DepthTriangle {
    double depth;
    sf::Vertex v[3];
};

void flushTriangles(sf::RenderTarget& target, std::vector<DepthTriangle>& tris) {
    std::sort(tris.begin(), tris.end(),
              [](const DepthTriangle& a, const DepthTriangle& b) { return a.depth > b.depth; });
    sf::VertexArray va(sf::Triangles);
    for (const DepthTriangle& t : tris) {
        va.append(t.v[0]);
        va.append(t.v[1]);
        va.append(t.v[2]);
    }
    target.draw(va);
    tris.clear();
}

// Треугольники шара добавляем в общий список с желе: при сортировке по глубине
// шар правильно закрывает желе и закрывается им.
void appendSphere(std::vector<DepthTriangle>& tris, const Simulation& sim, const Camera& cam) {
    const Vec3 c = sim.spherePos();
    const double R = sim.sphereRadius();
    auto point = [&](int ring, int seg) {
        const double theta = 3.14159265358979 * ring / kSphereRings;      // от верхнего полюса
        const double phi = 2.0 * 3.14159265358979 * seg / kSphereSegments;
        return Vec3(std::sin(theta) * std::cos(phi), std::cos(theta), std::sin(theta) * std::sin(phi));
    };
    auto shade = [&](const Vec3& n) {
        const Vec3 toEye = (cam.eye() - (c + n * R)).normalized();
        const double diffuse = std::max(0.0, n.dot(kLightDir));
        const double spec = 0.7 * std::pow(std::max(0.0, n.dot((kLightDir + toEye).normalized())), 60.0);
        const double light = kAmbient + kDiffuse * diffuse;
        return sf::Color(toByte(kSphereColor.x * light + spec), toByte(kSphereColor.y * light + spec),
                         toByte(kSphereColor.z * light + spec));
    };
    for (int r = 0; r < kSphereRings; ++r) {
        for (int sgm = 0; sgm < kSphereSegments; ++sgm) {
            const Vec3 n[4] = {point(r, sgm), point(r + 1, sgm), point(r + 1, sgm + 1), point(r, sgm + 1)};
            const Vec3 mid = (n[0] + n[2]).normalized();
            if (mid.dot(cam.eye() - (c + mid * R)) <= 0.0) continue;  // задняя сторона
            const int idx[2][3] = {{0, 1, 2}, {0, 2, 3}};
            for (const auto& t : idx) {
                DepthTriangle dt;
                double depth[3];
                bool ok = true;
                for (int i = 0; i < 3; ++i) {
                    ok = ok && cam.project(c + n[t[i]] * R, dt.v[i].position, depth[i]);
                    dt.v[i].color = shade(n[t[i]]);
                }
                if (!ok) continue;
                dt.depth = (depth[0] + depth[1] + depth[2]) / 3.0;
                tris.push_back(dt);
            }
        }
    }
}

// Квадрат из 4 точек (в порядке обхода) → два треугольника в массив.
bool appendQuad(sf::VertexArray& va, const Camera& cam, const Vec3 p[4], const sf::Color& c) {
    sf::Vector2f s[4];
    double depth;
    for (int i = 0; i < 4; ++i) {
        if (!cam.project(p[i], s[i], depth)) return false;
    }
    const int order[6] = {0, 1, 2, 0, 2, 3};
    for (int i : order) va.append(sf::Vertex(s[i], c));
    return true;
}

}  // namespace

void Renderer::draw(sf::RenderTarget& target, const Simulation& sim, const Camera& camera,
                    const ViewOptions& options) {
    drawBackground(target, camera);
    drawGround(target, camera);
    drawPlate(target, sim, camera);
    if (sim.exploded()) return;  // координаты точек уже бессмысленны - желе не рисуем
    drawShadow(target, sim, camera);
    const bool ghost = options.anyInternals();
    if (options.surface) {
        drawJelly(target, sim, camera, ghost);
    } else if (sim.hasSphere()) {
        std::vector<DepthTriangle> tris;
        appendSphere(tris, sim, camera);
        flushTriangles(target, tris);
    }
    drawSprings(target, sim, camera, options);
    if (options.nodes) drawNodes(target, sim, camera);
    drawGrab(target, sim, camera);
}

void Renderer::drawBackground(sf::RenderTarget& target, const Camera& camera) {
    const sf::FloatRect& r = camera.viewport();
    sf::VertexArray va(sf::Quads, 4);
    va[0] = sf::Vertex({r.left, r.top}, kSkyTop);
    va[1] = sf::Vertex({r.left + r.width, r.top}, kSkyTop);
    va[2] = sf::Vertex({r.left + r.width, r.top + r.height}, kSkyBottom);
    va[3] = sf::Vertex({r.left, r.top + r.height}, kSkyBottom);
    target.draw(va);
}

void Renderer::drawGround(sf::RenderTarget& target, const Camera& camera) {
    sf::VertexArray va(sf::Triangles);
    const int tiles = static_cast<int>(2.0 * kGroundExtent / kGroundTile);
    for (int i = 0; i < tiles; ++i) {
        for (int k = 0; k < tiles; ++k) {
            const double x0 = -kGroundExtent + i * kGroundTile;
            const double z0 = -kGroundExtent + k * kGroundTile;
            const Vec3 p[4] = {{x0, 0, z0}, {x0 + kGroundTile, 0, z0},
                               {x0 + kGroundTile, 0, z0 + kGroundTile}, {x0, 0, z0 + kGroundTile}};
            appendQuad(va, camera, p, ((i + k) % 2) ? kGroundA : kGroundB);
        }
    }
    target.draw(va);
}

void Renderer::drawPlate(sf::RenderTarget& target, const Simulation& sim, const Camera& camera) {
    const Platform& plate = sim.platform();
    const Vec3 c = plate.position();
    const double h = plate.halfSize();
    const double t = plate.thickness();
    // 8 вершин коробки: верхняя грань на высоте c.y
    const Vec3 v[8] = {
        {c.x - h, c.y, c.z - h}, {c.x + h, c.y, c.z - h}, {c.x + h, c.y, c.z + h}, {c.x - h, c.y, c.z + h},
        {c.x - h, c.y - t, c.z - h}, {c.x + h, c.y - t, c.z - h}, {c.x + h, c.y - t, c.z + h}, {c.x - h, c.y - t, c.z + h}};
    struct Face { int idx[4]; Vec3 normal; sf::Color color; };
    const Face faces[] = {
        {{0, 1, 2, 3}, {0, 1, 0}, kPlateTop},
        {{4, 5, 6, 7}, {0, -1, 0}, kPlateSide},
        {{1, 5, 6, 2}, {1, 0, 0}, kPlateSide},
        {{0, 4, 7, 3}, {-1, 0, 0}, kPlateSide},
        {{2, 6, 7, 3}, {0, 0, 1}, kPlateSide},
        {{0, 1, 5, 4}, {0, 0, -1}, kPlateSide},
    };
    sf::VertexArray va(sf::Triangles);
    for (const Face& f : faces) {
        const Vec3 center = (v[f.idx[0]] + v[f.idx[2]]) * 0.5;
        if (f.normal.dot(camera.eye() - center) <= 0.0) continue;  // грань к нам спиной
        // Простая освещённость боковых граней.
        const double light = kAmbient + kDiffuse * std::max(0.0, f.normal.dot(kLightDir));
        const sf::Color col(toByte(f.color.r / 255.0 * light + 0.15),
                            toByte(f.color.g / 255.0 * light + 0.15),
                            toByte(f.color.b / 255.0 * light + 0.15));
        const Vec3 quad[4] = {v[f.idx[0]], v[f.idx[1]], v[f.idx[2]], v[f.idx[3]]};
        appendQuad(va, camera, quad, col);
    }
    target.draw(va);

    // Контур верхней грани - чтобы тарелка читалась на светлом полу.
    sf::VertexArray edge(sf::LineStrip);
    double depth;
    for (int i = 0; i <= 4; ++i) {
        sf::Vector2f s;
        if (camera.project(v[i % 4], s, depth)) edge.append(sf::Vertex(s, kPlateEdge));
    }
    target.draw(edge);
}

void Renderer::drawShadow(sf::RenderTarget& target, const Simulation& sim, const Camera& camera) {
    // Тень от света сверху: проецируем верхнюю грань желе вертикально вниз.
    const Platform& plate = sim.platform();
    const auto& nodes = sim.body().nodes();
    sf::VertexArray va(sf::Triangles);
    for (const Triangle& t : sim.body().topFace()) {
        sf::Vector2f s[3];
        bool ok = true;
        double depth;
        const int ids[3] = {t.a, t.b, t.c};
        for (int i = 0; i < 3; ++i) {
            Vec3 p = nodes[ids[i]].x;
            p.y = (plate.coversXZ(p) ? plate.position().y : 0.0) + kShadowLift;
            ok = ok && camera.project(p, s[i], depth);
        }
        if (!ok) continue;
        for (const sf::Vector2f& point : s) va.append(sf::Vertex(point, kShadow));
    }
    // Тень шара: круг радиуса R на тарелке или на полу под ним.
    if (sim.hasSphere()) {
        const Vec3 c = sim.spherePos();
        const double y = (plate.coversXZ(c) ? plate.position().y : 0.0) + kShadowLift;
        sf::Vector2f center, prev, cur;
        double depth;
        if (camera.project(Vec3(c.x, y, c.z), center, depth)) {
            for (int i = 0; i <= kSphereSegments; ++i) {
                const double a = 2.0 * 3.14159265358979 * i / kSphereSegments;
                const Vec3 p(c.x + sim.sphereRadius() * std::cos(a), y, c.z + sim.sphereRadius() * std::sin(a));
                if (!camera.project(p, cur, depth)) break;
                if (i > 0) {
                    va.append(sf::Vertex(center, kShadow));
                    va.append(sf::Vertex(prev, kShadow));
                    va.append(sf::Vertex(cur, kShadow));
                }
                prev = cur;
            }
        }
    }
    target.draw(va);
}

void Renderer::drawJelly(sf::RenderTarget& target, const Simulation& sim, const Camera& camera,
                         bool translucent) {
    const auto& nodes = sim.body().nodes();
    const auto& surface = sim.body().surface();

    // Нормали в вершинах (усреднение по треугольникам) - даёт гладкое «глянцевое» желе.
    std::vector<Vec3> normals(nodes.size());
    for (const Triangle& t : surface) {
        const Vec3 n = (nodes[t.b].x - nodes[t.a].x).cross(nodes[t.c].x - nodes[t.a].x);
        normals[t.a] += n;
        normals[t.b] += n;
        normals[t.c] += n;
    }

    const sf::Uint8 alpha = translucent ? kJellyGhostAlpha : kJellyOpaqueAlpha;
    auto shade = [&](int idx) {
        const Vec3 n = normals[idx].normalized();
        const Vec3 toEye = (camera.eye() - nodes[idx].x).normalized();
        const double diffuse = std::max(0.0, n.dot(kLightDir));
        const Vec3 halfVec = (kLightDir + toEye).normalized();
        const double spec = kSpecular * std::pow(std::max(0.0, n.dot(halfVec)), kShininess);
        // Подсветка по краю (эффект Френеля) - желе выглядит полупрозрачным.
        const double rim = 0.25 * std::pow(1.0 - std::max(0.0, n.dot(toEye)), 3.0);
        const double light = kAmbient + kDiffuse * diffuse;
        return sf::Color(toByte(kJellyColor.x * light + spec + rim),
                         toByte(kJellyColor.y * light + spec + rim * 0.5),
                         toByte(kJellyColor.z * light + spec + rim * 0.6), alpha);
    };

    std::vector<DepthTriangle> tris;
    tris.reserve(surface.size());
    for (const Triangle& t : surface) {
        const Vec3& a = nodes[t.a].x;
        const Vec3& b = nodes[t.b].x;
        const Vec3& c = nodes[t.c].x;
        const Vec3 faceNormal = (b - a).cross(c - a);
        const Vec3 centroid = (a + b + c) / 3.0;
        if (!translucent && faceNormal.dot(camera.eye() - centroid) <= 0.0) continue;

        DepthTriangle dt;
        double da, db, dc;
        if (!camera.project(a, dt.v[0].position, da) || !camera.project(b, dt.v[1].position, db) ||
            !camera.project(c, dt.v[2].position, dc)) {
            continue;
        }
        dt.depth = (da + db + dc) / 3.0;
        dt.v[0].color = shade(t.a);
        dt.v[1].color = shade(t.b);
        dt.v[2].color = shade(t.c);
        tris.push_back(dt);
    }
    if (sim.hasSphere()) appendSphere(tris, sim, camera);
    flushTriangles(target, tris);
}

void Renderer::drawSprings(sf::RenderTarget& target, const Simulation& sim, const Camera& camera,
                           const ViewOptions& options) {
    if (!options.structural && !options.shear && !options.bend) return;
    const auto& nodes = sim.body().nodes();
    sf::VertexArray va(sf::Lines);
    for (const Spring& s : sim.body().springs()) {
        const bool visible = (s.type == SpringType::Structural && options.structural) ||
                             (s.type == SpringType::Shear && options.shear) ||
                             (s.type == SpringType::Bend && options.bend);
        if (!visible) continue;
        sf::Vector2f pa, pb;
        double da, db;
        if (!camera.project(nodes[s.a].x, pa, da) || !camera.project(nodes[s.b].x, pb, db)) continue;
        // Цвет: белый - длина как в покое, красный - растянута, синий - сжата.
        const double strain = sim.springStrain(s) / kStrainColorRange;
        const double t = std::min(1.0, std::fabs(strain));
        sf::Color color = lerp(kSpringNeutral, strain > 0 ? kSpringStretched : kSpringCompressed, t);
        color.a = s.type == SpringType::Structural ? 230 : 150;
        va.append(sf::Vertex(pa, color));
        va.append(sf::Vertex(pb, color));
    }
    target.draw(va);
}

void Renderer::drawNodes(sf::RenderTarget& target, const Simulation& sim, const Camera& camera) {
    const auto& nodes = sim.body().nodes();
    sf::VertexArray va(sf::Quads);
    const float h = kNodeSizePx * 0.5f;
    for (const Node& node : nodes) {
        sf::Vector2f p;
        double depth;
        if (!camera.project(node.x, p, depth)) continue;
        const sf::Color c = node.pinned ? kNodePinned : kNodeFree;
        va.append(sf::Vertex({p.x - h, p.y - h}, c));
        va.append(sf::Vertex({p.x + h, p.y - h}, c));
        va.append(sf::Vertex({p.x + h, p.y + h}, c));
        va.append(sf::Vertex({p.x - h, p.y + h}, c));
    }
    target.draw(va);
}

void Renderer::drawGrab(sf::RenderTarget& target, const Simulation& sim, const Camera& camera) {
    if (sim.grabbedNode() < 0) return;
    sf::Vector2f a, b;
    double depth;
    if (!camera.project(sim.body().nodes()[sim.grabbedNode()].x, a, depth) ||
        !camera.project(sim.grabTarget(), b, depth)) {
        return;
    }
    sf::Vertex line[2] = {sf::Vertex(a, kGrabColor), sf::Vertex(b, kGrabColor)};
    target.draw(line, 2, sf::Lines);
    sf::CircleShape dot(5.f);
    dot.setOrigin(5.f, 5.f);
    dot.setPosition(b);
    dot.setFillColor(kGrabColor);
    target.draw(dot);
}
