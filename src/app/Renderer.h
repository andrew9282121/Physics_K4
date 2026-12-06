// Renderer.h: отрисовка сцены (пол, тарелка, тень, поверхность желе),
// а также «скрытые элементы» модели - массы и пружины с цветом деформации.
#pragma once

#include <SFML/Graphics.hpp>

#include "Camera.h"
#include "physics/Simulation.h"

struct ViewOptions {
    bool surface = true;      // поверхность желе
    bool nodes = false;       // точки-массы
    bool structural = false;  // пружины вдоль рёбер
    bool shear = false;       // диагональные (сдвиговые) пружины
    bool bend = false;        // изгибные пружины

    bool anyInternals() const { return nodes || structural || shear || bend; }
};

class Renderer {
public:
    void draw(sf::RenderTarget& target, const Simulation& sim, const Camera& camera,
              const ViewOptions& options);

private:
    void drawBackground(sf::RenderTarget& target, const Camera& camera);
    void drawGround(sf::RenderTarget& target, const Camera& camera);
    void drawPlate(sf::RenderTarget& target, const Simulation& sim, const Camera& camera);
    void drawShadow(sf::RenderTarget& target, const Simulation& sim, const Camera& camera);
    void drawJelly(sf::RenderTarget& target, const Simulation& sim, const Camera& camera,
                   bool translucent);
    void drawSprings(sf::RenderTarget& target, const Simulation& sim, const Camera& camera,
                     const ViewOptions& options);
    void drawNodes(sf::RenderTarget& target, const Simulation& sim, const Camera& camera);
    void drawGrab(sf::RenderTarget& target, const Simulation& sim, const Camera& camera);
};
