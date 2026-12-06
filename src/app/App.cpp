// App.cpp: главный цикл, интерфейс на русском, демо-режим.
#include "App.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <iostream>

namespace {

constexpr unsigned kWindowWidth = 1280;
constexpr unsigned kWindowHeight = 800;
constexpr float kPanelWidth = 332.f;
constexpr float kPanelPadding = 16.f;
constexpr double kMaxFrameTime = 0.05;      // с - защита от «рывка» после паузы окна
constexpr double kSlowMotionFactor = 0.25;
constexpr double kDemoFrameTime = 1.0 / 30.0;  // демо пишется ровно 30 кадр/с
constexpr double kPlotWindow = 10.0;        // с - сколько секунд показывает график
constexpr float kPickRadiusPx = 16.f;
constexpr double kOrbitSpeed = 0.008;       // рад на пиксель
constexpr double kZoomStep = 0.1;
constexpr double kStabilityLimit = 2.0;     // ω·Δt < 2 - граница устойчивости

const sf::Color kPanelBg(28, 31, 40);
const sf::Color kOverlayBg(15, 17, 24, 190);
const sf::Color kText(232, 234, 240);
const sf::Color kTextDim(160, 166, 180);
const sf::Color kGood(110, 220, 140);
const sf::Color kWarn(255, 200, 70);
const sf::Color kBad(255, 90, 90);
const sf::Color kKineticColor(255, 160, 60);
const sf::Color kElasticColor(90, 190, 255);

// Число с запятой, как принято в русском тексте: 0,50
std::string num(double v, int decimals) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
    std::string s(buf);
    std::replace(s.begin(), s.end(), '.', ',');
    return s;
}

bool loadFont(sf::Font& font, const std::vector<std::string>& paths) {
    for (const std::string& p : paths) {
        if (font.loadFromFile(p)) return true;
    }
    return false;
}

}  // namespace

App::App(bool demo, const std::string& frameDir) : demo_(demo), frameDir_(frameDir) {
    window_.create(sf::VideoMode(kWindowWidth, kWindowHeight),
                   ui::utf8(u8"Желе: модель масс и пружин"),  // begin и end от одной строки
                   sf::Style::Titlebar | sf::Style::Close, sf::ContextSettings(0, 0, 4));
    window_.setVerticalSyncEnabled(frameDir_.empty());

    // Шрифт с кириллицей: сначала из папки assets рядом с программой, потом системные.
    const std::vector<std::string> regular = {
        "assets/DejaVuSans.ttf", "../assets/DejaVuSans.ttf", "../../assets/DejaVuSans.ttf",
        "C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"};
    const std::vector<std::string> bold = {
        "assets/DejaVuSans-Bold.ttf", "../assets/DejaVuSans-Bold.ttf",
        "../../assets/DejaVuSans-Bold.ttf", "C:/Windows/Fonts/segoeuib.ttf",
        "C:/Windows/Fonts/arialbd.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"};
    if (!loadFont(font_, regular)) std::cerr << "Font not found: put assets/ next to the exe\n";
    if (!loadFont(fontBold_, bold)) fontBold_ = font_;

    camera_.setViewport({kPanelWidth, 0.f, kWindowWidth - kPanelWidth,
                         static_cast<float>(kWindowHeight)});
    sim_.reset(Scene::Plate);
    buildUi();
    if (demo_) setupDemo();
}

// Интерфейс
void App::setScene(Scene scene) {
    pull_ = false;
    vibration_ = false;
    sim_.reset(scene);
    sim_.setPull(false, pullForce_);
    samples_.clear();
    drag_ = Drag::None;
    needRebuild_ = true;
}

void App::buildUi() {
    using Fn = ui::Button::LabelFn;
    auto text = [](const char* s) { return Fn([s]() { return std::string(s); }); };
    PhysicsParams& p = sim_.params();
    const Scene scene = sim_.scene();

    panel_.clear(kPanelPadding, 52.f, kPanelWidth - 2 * kPanelPadding);

    panel_.header(u8"СЦЕНА");
    panel_.button(text(u8"1. Желе на тарелке"), [this] { setScene(Scene::Plate); },
                  [this] { return sim_.scene() == Scene::Plate; });
    panel_.button(text(u8"2. Падение с высоты"), [this] { setScene(Scene::Drop); },
                  [this] { return sim_.scene() == Scene::Drop; });
    panel_.button(text(u8"3. Растяжение силой"), [this] { setScene(Scene::Stretch); },
                  [this] { return sim_.scene() == Scene::Stretch; });
    panel_.button(text(u8"4. Шар падает на желе"), [this] { setScene(Scene::Sphere); },
                  [this] { return sim_.scene() == Scene::Sphere; });

    panel_.header(u8"ДЕЙСТВИЯ");
    if (scene == Scene::Plate) {
        panel_.buttonRow({{text(u8"← Толчок"), [this] { sim_.jolt(-1); }},
                          {text(u8"Толчок →"), [this] { sim_.jolt(+1); }}});
        panel_.buttonRow(
            {{text(u8"↑ Подбросить"), [this] { sim_.hop(); }},
             {Fn([this] { return std::string(vibration_ ? u8"Вибрация: вкл" : u8"Вибрация: выкл"); }),
              [this] {
                  vibration_ = !vibration_;
                  sim_.setVibration(vibration_, vibrationHz_);
              }}});
        panel_.slider(&vibrationHz_, 1.0, 15.0, false,
                      [](double v) { return u8"Частота вибрации f = " + num(v, 1) + u8" Гц"; },
                      [this] { sim_.setVibration(vibration_, vibrationHz_); });
    } else if (scene == Scene::Drop) {
        panel_.button(text(u8"Бросить ещё раз"), [this] { setScene(Scene::Drop); });
    } else if (scene == Scene::Sphere) {
        panel_.button(text(u8"Бросить шар ещё раз"), [this] { setScene(Scene::Sphere); });
        panel_.buttonRow({{text(u8"← Толчок"), [this] { sim_.jolt(-1); }},
                          {text(u8"Толчок →"), [this] { sim_.jolt(+1); }}});
        panel_.slider(&sphereMass_, cfg::kMinSphereMass, cfg::kMaxSphereMass, false,
                      [](double v) { return u8"Масса шара m = " + num(v, 2) + u8" кг"; },
                      [this] { sim_.setSphereMass(sphereMass_); });
        panel_.slider(&sphereOffset_, -cfg::kMaxSphereOffset, cfg::kMaxSphereOffset, false,
                      [](double v) { return u8"Смещение шара = " + num(v * 1000.0, 0) + u8" мм"; },
                      [this] { sim_.setSphereOffset(sphereOffset_); });
    } else {
        panel_.button(Fn([this] { return std::string(pull_ ? u8"Сила F: приложена" : u8"Приложить силу F ↑"); }),
                      [this] {
                          if (!pull_) heightBeforePull_ = sim_.diagnostics().height;
                          pull_ = !pull_;
                          sim_.setPull(pull_, pullForce_);
                      },
                      [this] { return pull_; });
        panel_.slider(&pullForce_, 0.0, 30.0, false,
                      [](double v) { return u8"Сила растяжения F = " + num(v, 1) + u8" Н"; },
                      [this] { sim_.setPull(pull_, pullForce_); });
    }
    panel_.buttonRow({{Fn([this] { return std::string(paused_ ? u8"Пуск" : u8"Пауза"); }),
                       [this] { paused_ = !paused_; }},
                      {text(u8"Сброс"), [this] { setScene(sim_.scene()); }},
                      {Fn([this] { return std::string(slowMotion_ ? u8"×1" : u8"×0,25"); }),
                       [this] { slowMotion_ = !slowMotion_; }}});

    panel_.header(u8"ПАРАМЕТРЫ ЖЕЛЕ");
    panel_.slider(&p.stiffness, cfg::kMinStiffness, cfg::kMaxStiffness, true,
                  [](double v) { return u8"Жёсткость пружин k = " + num(v, 0) + u8" Н/м"; });
    panel_.slider(&p.dampingRatio, 0.0, 1.0, false,
                  [](double v) { return u8"Демпфирование ζ = " + num(v, 2); });
    panel_.slider(&p.timeStep, cfg::kMinTimeStep, cfg::kMaxTimeStep, true,
                  [](double v) { return u8"Шаг по времени Δt = " + num(v * 1000.0, 2) + u8" мс"; });
    if (scene != Scene::Stretch) {
        panel_.slider(&p.friction, 0.0, 1.5, false,
                      [](double v) { return u8"Трение о тарелку μ = " + num(v, 2); });
    }
    panel_.slider(&p.volumeStiffness, 0.0, 20000.0, false,
                  [](double v) { return u8"Упругость объёма K_V = " + num(v, 0) + u8" Па"; });
    panel_.checkbox(u8"Сохранять объём (давление)", &p.volumePreservation);
    if (scene != Scene::Stretch) panel_.checkbox(u8"Прилипание к тарелке", &p.adhesion);
    panel_.checkbox(u8"Самостолкновения точек", &p.selfCollision);
    panel_.checkbox(u8"Явный Эйлер (для сравнения)", &explicitEuler_, [this] {
        sim_.params().integrator =
            explicitEuler_ ? Integrator::ExplicitEuler : Integrator::SemiImplicitEuler;
    });

    panel_.header(u8"ПОКАЗАТЬ СКРЫТОЕ  (Tab)");
    panel_.checkboxPair(u8"Поверхность", &view_.surface, u8"Массы", &view_.nodes);
    panel_.checkboxPair(u8"Пружины-рёбра", &view_.structural, u8"Диагонали", &view_.shear);
    panel_.checkbox(u8"Изгибные пружины (через точку)", &view_.bend);
}

// События
void App::handleEvent(const sf::Event& event) {
    if (event.type == sf::Event::Closed) {
        window_.close();
        return;
    }
    if (event.type == sf::Event::KeyPressed) {
        handleKey(event.key.code);
        return;
    }
    if (panel_.handleEvent(event)) return;
    handleViewMouse(event);
}

void App::handleKey(sf::Keyboard::Key key) {
    switch (key) {
        case sf::Keyboard::Escape: window_.close(); break;
        case sf::Keyboard::Left: sim_.jolt(-1); break;
        case sf::Keyboard::Right: sim_.jolt(+1); break;
        case sf::Keyboard::Space: sim_.jolt(+1); break;
        case sf::Keyboard::Up: sim_.hop(); break;
        case sf::Keyboard::R: setScene(sim_.scene()); break;
        case sf::Keyboard::P: paused_ = !paused_; break;
        case sf::Keyboard::S: slowMotion_ = !slowMotion_; break;
        case sf::Keyboard::L: toggleLogging(); break;
        case sf::Keyboard::F12:
        case sf::Keyboard::K: screenshotRequested_ = true; break;
        case sf::Keyboard::Num1: setScene(Scene::Plate); break;
        case sf::Keyboard::Num2: setScene(Scene::Drop); break;
        case sf::Keyboard::Num3: setScene(Scene::Stretch); break;
        case sf::Keyboard::Num4: setScene(Scene::Sphere); break;
        case sf::Keyboard::Tab: {
            const bool show = !view_.anyInternals();
            view_.nodes = view_.structural = view_.shear = show;
            break;
        }
        default: break;
    }
}

int App::pickNode(float mx, float my, double& depth) const {
    int best = -1;
    double bestDepth = 1e9;
    const auto& nodes = sim_.body().nodes();
    for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
        sf::Vector2f s;
        double d;
        if (!camera_.project(nodes[i].x, s, d)) continue;
        const float dx = s.x - mx, dy = s.y - my;
        if (dx * dx + dy * dy > kPickRadiusPx * kPickRadiusPx) continue;
        if (d < bestDepth) {  // из попавших под курсор берём ближайшую к камере
            bestDepth = d;
            best = i;
        }
    }
    depth = bestDepth;
    return best;
}

void App::handleViewMouse(const sf::Event& event) {
    if (event.type == sf::Event::MouseWheelScrolled) {
        camera_.zoom(1.0 - kZoomStep * event.mouseWheelScroll.delta);
    } else if (event.type == sf::Event::MouseButtonPressed) {
        const float mx = static_cast<float>(event.mouseButton.x);
        const float my = static_cast<float>(event.mouseButton.y);
        if (mx < kPanelWidth) return;
        lastMouse_ = {event.mouseButton.x, event.mouseButton.y};
        if (event.mouseButton.button == sf::Mouse::Left) {
            double depth;
            const int node = pickNode(mx, my, depth);
            if (node >= 0) {
                grabDepth_ = depth;
                sim_.beginGrab(node, sim_.body().nodes()[node].x);
                drag_ = Drag::Grab;
                return;
            }
        }
        drag_ = Drag::Orbit;
    } else if (event.type == sf::Event::MouseMoved) {
        const sf::Vector2i m(event.mouseMove.x, event.mouseMove.y);
        if (drag_ == Drag::Orbit) {
            camera_.orbit(-(m.x - lastMouse_.x) * kOrbitSpeed, (m.y - lastMouse_.y) * kOrbitSpeed);
        } else if (drag_ == Drag::Grab) {
            sim_.moveGrab(camera_.unproject(static_cast<float>(m.x), static_cast<float>(m.y), grabDepth_));
        }
        lastMouse_ = m;
    } else if (event.type == sf::Event::MouseButtonReleased) {
        if (drag_ == Drag::Grab) sim_.endGrab();
        drag_ = Drag::None;
    }
}

// Симуляция
void App::updateSimulation(double realDt) {
    if (paused_) {
        lastSubsteps_ = 0;
        return;
    }
    const double simDt = std::min(realDt, kMaxFrameTime) * (slowMotion_ ? kSlowMotionFactor : 1.0);
    lastSubsteps_ = sim_.advance(simDt);
    recordSample();
}

void App::recordSample() {
    const Diagnostics d = sim_.diagnostics();
    samples_.push_back({d.time, d.kinetic, d.elastic});
    while (!samples_.empty() && samples_.front().t < d.time - kPlotWindow) samples_.pop_front();
    if (logging_ && log_) {
        const Platform& pl = sim_.platform();
        log_ << d.time << ',' << d.kinetic << ',' << d.elastic << ',' << d.gravity << ','
             << d.height << ',' << d.shearOffset << ',' << d.bottomY << ',' << d.volumeRatio << ','
             << pl.position().x << ',' << pl.position().y << ',' << sim_.params().stiffness << ','
             << sim_.params().dampingRatio << ',' << sim_.params().timeStep << '\n';
    }
}

void App::toggleLogging() {
    if (logging_) {
        log_.close();
        logging_ = false;
        return;
    }
    const std::string name = "jelly_log_" + std::to_string(std::time(nullptr)) + ".csv";
    log_.open(name);
    log_ << "t_s,E_kin_J,E_el_J,E_grav_J,height_m,shear_m,bottom_y_m,volume_ratio,"
            "plate_x_m,plate_y_m,k_N_per_m,zeta,dt_s\n";
    logging_ = static_cast<bool>(log_);
}

void App::saveScreenshot() {
    sf::Texture tex;
    tex.create(window_.getSize().x, window_.getSize().y);
    tex.update(window_);
    const std::string name = "screenshot_" + std::to_string(std::time(nullptr)) + ".png";
    tex.copyToImage().saveToFile(name);
}

// Отрисовка
void App::drawLine(const std::string& s, float x, float y, unsigned size, sf::Color color,
                   bool bold) {
    sf::Text t(ui::utf8(s), bold ? fontBold_ : font_, size);
    t.setFillColor(color);
    t.setPosition(std::round(x), std::round(y));
    window_.draw(t);
}

void App::drawPanelBackground() {
    sf::RectangleShape bg({kPanelWidth, static_cast<float>(kWindowHeight)});
    bg.setFillColor(kPanelBg);
    window_.draw(bg);
    drawLine(u8"Желейный куб", kPanelPadding, 8.f, 20, kText, true);
    drawLine(u8"модель «массы + пружины», C++/SFML", kPanelPadding, 33.f, 12, kTextDim);
}

void App::appendStateLines(InfoLines& lines, const Diagnostics& d) const {
    const PhysicsParams& p = sim_.params();
    lines.push_back({u8"Eкин = " + num(d.kinetic * 1000.0, 2) + u8" мДж     Eупр = " +
                         num(d.elastic * 1000.0, 2) + u8" мДж",
                     kText});
    const double compression = (cfg::kCubeSize - d.height) / cfg::kCubeSize * 100.0;
    lines.push_back({u8"Высота " + num(d.height * 1000.0, 1) + u8" мм (сжатие " +
                         num(compression, 1) + u8" %)     сдвиг верха " +
                         num(d.shearOffset * 1000.0, 1) + u8" мм     объём " +
                         num(d.volumeRatio * 100.0, 1) + u8" %",
                     kText});
    const sf::Color stabColor = d.stabilityNumber < 0.5 * kStabilityLimit ? kGood
                                : d.stabilityNumber < kStabilityLimit     ? kWarn
                                                                          : kBad;
    lines.push_back({u8"Устойчивость: ω_max·Δt = " + num(d.stabilityNumber, 2) +
                         u8"  (ω_max ≈ " + num(d.omegaMax, 0) + u8" рад/с, нужно < 2)" +
                         (p.integrator == Integrator::ExplicitEuler ? u8"   ЯВНЫЙ ЭЙЛЕР!" : ""),
                     p.integrator == Integrator::ExplicitEuler ? kBad : stabColor});

    if (sim_.scene() == Scene::Sphere) {
        lines.push_back({u8"Шар: скорость " + num(d.sphereSpeed, 2) + u8" м/с, до тарелки " +
                             num(d.sphereGap * 1000.0, 1) + u8" мм, точек касается: " +
                             std::to_string(d.sphereContacts),
                         kTextDim});
    } else if (sim_.scene() == Scene::Plate) {
        const double acc = sim_.platform().acceleration().length();
        lines.push_back({u8"Ускорение тарелки: " + num(acc, 1) + u8" м/с² (" +
                             num(acc / cfg::kGravity, 1) + u8" g)     прилипших точек: " +
                             std::to_string(d.pinnedCount),
                         kTextDim});
    } else if (sim_.scene() == Scene::Drop) {
        lines.push_back({u8"Высота низа над тарелкой: " +
                             num((d.bottomY - sim_.platform().position().y) * 1000.0, 1) +
                             u8" мм     столкновений точек между собой: " +
                             std::to_string(d.selfContacts),
                         kTextDim});
    } else if (pull_) {
        const double dh = d.height - heightBeforePull_;
        std::string s = u8"F = " + num(pullForce_, 1) + u8" Н   удлинение Δh = " +
                        num(dh * 1000.0, 2) + u8" мм";
        if (dh > 1e-5) s += u8"   k_эфф = F/Δh = " + num(pullForce_ / dh, 0) + u8" Н/м";
        lines.push_back({s, kWarn});
    }
}

void App::drawInfo() {
    const Diagnostics d = sim_.diagnostics();
    const float x = kPanelWidth + 14.f;
    float y = 12.f;
    const float lineH = 19.f;

    InfoLines lines;
    lines.push_back({u8"t = " + num(d.time, 2) + u8" с     подшагов за кадр: " +
                         std::to_string(lastSubsteps_) + u8"     " + num(fps_, 0) + u8" FPS" +
                         (slowMotion_ ? u8"     замедление ×0,25" : "") +
                         (paused_ ? u8"     ПАУЗА" : "") + (logging_ ? u8"     ● запись CSV" : ""),
                     kText});
    lines.push_back({u8"Масса M = " + num(sim_.body().totalMass(), 2) + u8" кг,  216 точек по " +
                         num(sim_.body().nodes().front().mass * 1000.0, 2) + u8" г,  " +
                         std::to_string(sim_.body().springs().size()) + u8" пружин",
                     kTextDim});
    if (d.exploded) {
        lines.push_back({u8"Значения не выводятся: координаты точек ушли в бесконечность", kBad});
    } else {
        appendStateLines(lines, d);
    }

    sf::RectangleShape bg({640.f, lineH * lines.size() + 12.f});
    bg.setPosition(x - 8.f, y - 6.f);
    bg.setFillColor(kOverlayBg);
    window_.draw(bg);
    for (const auto& l : lines) {
        drawLine(l.first, x, y, 14, l.second);
        y += lineH;
    }
}

void App::drawEnergyPlot() {
    const float w = 380.f, h = 150.f;
    const float x0 = kWindowWidth - w - 14.f;
    const float y0 = kWindowHeight - h - 40.f;
    sf::RectangleShape bg({w, h});
    bg.setPosition(x0, y0);
    bg.setFillColor(kOverlayBg);
    window_.draw(bg);
    drawLine(u8"Энергия, мДж, последние 10 с", x0 + 8.f, y0 + 4.f, 13, kText);
    drawLine(u8"■ кинетическая", x0 + 8.f, y0 + h - 20.f, 12, kKineticColor);
    drawLine(u8"■ упругая", x0 + 130.f, y0 + h - 20.f, 12, kElasticColor);
    if (samples_.size() < 2) return;

    double maxE = 1e-6;
    for (const Sample& s : samples_) maxE = std::max(maxE, std::max(s.kinetic, s.elastic));
    maxE *= 1.1;
    drawLine(u8"макс " + num(maxE * 1000.0, 2), x0 + w - 110.f, y0 + 4.f, 12, kTextDim);

    const float px = x0 + 8.f, py = y0 + 24.f, pw = w - 16.f, ph = h - 50.f;
    const double tEnd = samples_.back().t;
    sf::VertexArray kin(sf::LineStrip), el(sf::LineStrip);
    for (const Sample& s : samples_) {
        const float sx = px + pw * static_cast<float>(1.0 - (tEnd - s.t) / kPlotWindow);
        kin.append(sf::Vertex({sx, py + ph * static_cast<float>(1.0 - s.kinetic / maxE)}, kKineticColor));
        el.append(sf::Vertex({sx, py + ph * static_cast<float>(1.0 - s.elastic / maxE)}, kElasticColor));
    }
    window_.draw(el);
    window_.draw(kin);
}

void App::drawHelp() {
    drawLine(u8"ЛКМ по желе: тянуть · ЛКМ/ПКМ по фону: вращать · колесо: зум · "
             u8"←/→ толчок · ↑ подброс · R сброс · L запись CSV · K снимок",
             kPanelWidth + 14.f, kWindowHeight - 24.f, 12, kTextDim);
}

void App::drawCaption() {
    if (caption_.empty()) return;
    sf::Text t(ui::utf8(caption_), fontBold_, 20);
    const sf::FloatRect b = t.getLocalBounds();
    const float cx = kPanelWidth + (kWindowWidth - kPanelWidth) * 0.5f;
    const float y = 190.f;
    sf::RectangleShape bg({b.width + 30.f, 40.f});
    bg.setPosition(cx - b.width * 0.5f - 15.f, y - 8.f);
    bg.setFillColor(sf::Color(196, 46, 74, 225));
    window_.draw(bg);
    t.setPosition(std::round(cx - b.width * 0.5f - b.left), y);
    t.setFillColor(sf::Color::White);
    window_.draw(t);
}

void App::drawExplosionWarning() {
    if (!sim_.exploded()) return;
    const float cx = kPanelWidth + (kWindowWidth - kPanelWidth) * 0.5f;
    sf::RectangleShape bg({620.f, 70.f});
    bg.setPosition(cx - 310.f, 330.f);
    bg.setFillColor(sf::Color(120, 20, 30, 235));
    window_.draw(bg);
    drawLine(u8"Симуляция «взорвалась»: численная неустойчивость!", cx - 290.f, 340.f, 18, kText, true);
    drawLine(u8"Уменьшите шаг Δt, жёсткость k или выключите явный Эйлер, затем «Сброс».",
             cx - 290.f, 368.f, 14, kText);
}

void App::render() {
    window_.clear();
    renderer_.draw(window_, sim_, camera_, view_);
    drawInfo();
    drawEnergyPlot();
    drawHelp();
    drawCaption();
    drawExplosionWarning();
    drawPanelBackground();
    panel_.draw(window_, font_);
}

// Демо-режим: заранее заданный сценарий для видео 30–60 с
void App::setupDemo() {
    PhysicsParams& p = sim_.params();
    auto setK = [this](double k) { sim_.params().stiffness = k; };
    auto internals = [this](bool on) { view_.nodes = view_.structural = view_.shear = on; };
    p = PhysicsParams();

    demoEvents_ = {
        {0.0, [=] { setScene(Scene::Plate); setK(60); internals(false); },
         u8"Сцена 1. Желе на тарелке: k = 60 Н/м, ζ = 0,04"},
        {1.5, [this] { sim_.jolt(+1); }, u8"Резкий толчок тарелки вправо (≈ 3g)"},
        {3.5, [this] { sim_.jolt(-1); }, u8"Толчок влево: верх отстаёт по инерции"},
        {5.5, [this] { sim_.hop(); }, u8"Подброс тарелки вверх"},
        {7.5, [=] { internals(true); },
         u8"Внутри: 216 масс и пружины (красный: растяжение, синий: сжатие)"},
        {8.0, [this] { sim_.jolt(+1); }, ""},
        {10.0, [this] { sim_.hop(); }, ""},
        {12.0, [=] { internals(false); setK(400); }, u8"Жёсткое желе k = 400 Н/м: колебания мельче и чаще"},
        {12.5, [this] { sim_.jolt(-1); }, ""},
        {14.5, [=] { setK(20); }, u8"Мягкое желе k = 20 Н/м: амплитуда больше, частота ниже"},
        {15.0, [this] { sim_.jolt(+1); }, ""},
        {17.5, [=] { setK(60); }, u8"Желе можно тянуть мышью"},
        {21.0, [this] { vibration_ = true; sim_.setVibration(true, 3.4); },
         u8"Вибрация тарелки 3,4 Гц ≈ собственная частота: резонанс"},
        {25.0, [this] { vibration_ = false; sim_.setVibration(false, 3.4); }, u8"Вибрацию выключили, колебания затухают"},
        {27.0, [=] { setScene(Scene::Drop); setK(60); }, u8"Сцена 2. Падение с высоты 30 см"},
        {30.5, [=] { setScene(Scene::Drop); setK(300); }, u8"То же падение, k = 300 Н/м: сжатие меньше"},
        {34.0, [=] { setScene(Scene::Stretch); setK(60); internals(true); },
         u8"Сцена 3. Низ зажат, к верху приложим силу"},
        {35.0, [this] { pullForce_ = 15.0; pull_ = true; heightBeforePull_ = sim_.diagnostics().height;
                        sim_.setPull(true, pullForce_); },
         u8"F = 15 Н вверх: пружины растянуты (красные)"},
        {38.0, [this] { pull_ = false; sim_.setPull(false, pullForce_); },
         u8"Силу сняли, форма восстанавливается"},
        {40.5, [=] { setScene(Scene::Plate); internals(false); explicitEuler_ = true;
                     sim_.params().integrator = Integrator::ExplicitEuler;
                     sim_.params().timeStep = 0.001; },
         u8"Для сравнения: явный метод Эйлера, Δt = 1 мс"},
        {41.0, [this] { sim_.jolt(+1); }, ""},
        {45.0, [=] { explicitEuler_ = false; sim_.params().integrator = Integrator::SemiImplicitEuler;
                     sim_.params().timeStep = cfg::kDefaultTimeStep; setScene(Scene::Sphere); setK(60); },
         u8"Сцена 4. Шар 0,3 кг падает на желе: импульс передаётся в обе стороны"},
        {48.5, [this] { sim_.jolt(+1); }, u8"Толчок тарелки: шар качается вместе с желе"},
        {51.0, [] {}, ""},
    };
    demoEnd_ = demoEvents_.back().time;
}

void App::updateDemo() {
    while (demoNext_ < demoEvents_.size() && demoEvents_[demoNext_].time <= demoClock_ + 1e-9) {
        const DemoEvent& e = demoEvents_[demoNext_];
        e.action();
        if (!e.caption.empty()) caption_ = e.caption;
        ++demoNext_;
    }
    if (needRebuild_) {
        buildUi();
        needRebuild_ = false;
    }

    // «Мышь» в демо: щипок за верхний угол и оттягивание в сторону 17,5–20 с.
    const double grabStart = 17.6, grabEnd = 19.6;
    const int n = sim_.body().gridN();
    const int corner = sim_.body().index(n - 1, n - 1, n - 1);
    static Vec3 grabOrigin;
    if (demoClock_ >= grabStart && demoClock_ < grabEnd) {
        if (sim_.grabbedNode() < 0) {
            grabOrigin = sim_.body().nodes()[corner].x;
            sim_.beginGrab(corner, grabOrigin);
        }
        const double s = std::min(1.0, (demoClock_ - grabStart) / 1.2);
        sim_.moveGrab(grabOrigin + Vec3(0.06, 0.06, 0.04) * s);
    } else if (demoClock_ >= grabEnd && sim_.grabbedNode() >= 0) {
        sim_.endGrab();
    }
}

int App::run() {
    sf::Clock clock;
    while (window_.isOpen()) {
        sf::Event event;
        while (window_.pollEvent(event)) handleEvent(event);
        if (needRebuild_) {  // пересобираем панель только вне обработчика клика
            buildUi();
            needRebuild_ = false;
        }

        const double realDt = clock.restart().asSeconds();
        fps_ = fps_ * 0.9f + 0.1f / static_cast<float>(std::max(realDt, 1e-4));

        if (demo_) {
            updateDemo();
            lastSubsteps_ = sim_.advance(kDemoFrameTime);
            recordSample();
            demoClock_ += kDemoFrameTime;
            if (!frameDir_.empty()) fps_ = 30.f;
        } else {
            updateSimulation(realDt);
        }

        render();

        if (demo_ && !frameDir_.empty()) {  // снимаем кадр до display()
            sf::Texture tex;
            tex.create(window_.getSize().x, window_.getSize().y);
            tex.update(window_);
            char name[64];
            std::snprintf(name, sizeof(name), "/frame_%05d.png", frameIndex_++);
            tex.copyToImage().saveToFile(frameDir_ + name);
        }
        if (screenshotRequested_) {
            saveScreenshot();
            screenshotRequested_ = false;
        }
        window_.display();
        if (demo_ && demoClock_ > demoEnd_) {
            if (!frameDir_.empty()) window_.close();
            else demo_ = false, caption_.clear();  // живое демо → дальше обычный режим
        }
    }
    return 0;
}
