// App.h: окно приложения, связывает симуляцию, отрисовку и интерфейс.
#pragma once

#include <deque>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include <SFML/Graphics.hpp>

#include "Camera.h"
#include "Renderer.h"
#include "Ui.h"
#include "physics/Simulation.h"

class App {
public:
    // demo = true - автоматический показ всех сцен; frameDir - куда сохранять кадры.
    App(bool demo, const std::string& frameDir);
    int run();

private:
    void buildUi();
    void setScene(Scene scene);
    void handleEvent(const sf::Event& event);
    void handleKey(sf::Keyboard::Key key);
    void handleViewMouse(const sf::Event& event);
    int pickNode(float mx, float my, double& depth) const;
    void updateSimulation(double realDt);
    void recordSample();

    void render();
    void drawPanelBackground();
    using InfoLines = std::vector<std::pair<std::string, sf::Color>>;
    void drawInfo();
    void appendStateLines(InfoLines& lines, const Diagnostics& d) const;
    void drawEnergyPlot();
    void drawHelp();
    void drawCaption();
    void drawExplosionWarning();
    void drawLine(const std::string& s, float x, float y, unsigned size, sf::Color color,
                  bool bold = false);

    void toggleLogging();
    void saveScreenshot();
    void setupDemo();
    void updateDemo();

    sf::RenderWindow window_;
    sf::Font font_;
    sf::Font fontBold_;
    Simulation sim_;
    Camera camera_;
    Renderer renderer_;
    ViewOptions view_;
    ui::Panel panel_;
    bool needRebuild_ = false;
    bool screenshotRequested_ = false;

    // Состояние управления
    bool paused_ = false;
    bool slowMotion_ = false;
    bool explicitEuler_ = false;
    bool vibration_ = false;
    double vibrationHz_ = cfg::kDefaultVibrationHz;
    bool pull_ = false;
    double pullForce_ = cfg::kDefaultPullForce;
    double heightBeforePull_ = 0.0;
    double sphereMass_ = cfg::kDefaultSphereMass;  // кг, для сцены с шаром
    double sphereOffset_ = 0.0;                    // м
    int lastSubsteps_ = 0;
    float fps_ = 0.f;

    // Мышь
    enum class Drag { None, Orbit, Grab };
    Drag drag_ = Drag::None;
    sf::Vector2i lastMouse_;
    double grabDepth_ = 0.0;

    // График энергии
    struct Sample { double t, kinetic, elastic; };
    std::deque<Sample> samples_;

    // CSV-журнал
    std::ofstream log_;
    bool logging_ = false;

    // Демо-режим
    struct DemoEvent { double time; std::function<void()> action; std::string caption; };
    bool demo_ = false;
    std::string frameDir_;
    std::vector<DemoEvent> demoEvents_;
    size_t demoNext_ = 0;
    double demoClock_ = 0.0;
    double demoEnd_ = 0.0;
    int frameIndex_ = 0;
    std::string caption_;
};
