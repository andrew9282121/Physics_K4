// Ui.h: простые виджеты на SFML: кнопка, ползунок, флажок, заголовок.
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <SFML/Graphics.hpp>

namespace ui {

// Строки в исходниках хранятся в UTF-8 (u8"..."), SFML нужен Unicode.
sf::String utf8(const std::string& s);

class Widget {
public:
    virtual ~Widget() = default;
    virtual void draw(sf::RenderTarget& target, const sf::Font& font) = 0;
    // true - событие обработано виджетом (камеру не крутим).
    virtual bool handleEvent(const sf::Event& event) { (void)event; return false; }
};

class Header : public Widget {
public:
    Header(sf::Vector2f pos, std::string text) : pos_(pos), text_(std::move(text)) {}
    void draw(sf::RenderTarget& target, const sf::Font& font) override;

private:
    sf::Vector2f pos_;
    std::string text_;
};

class Button : public Widget {
public:
    using LabelFn = std::function<std::string()>;
    Button(sf::FloatRect rect, LabelFn label, std::function<void()> onClick,
           std::function<bool()> isActive = nullptr)
        : rect_(rect), label_(std::move(label)), onClick_(std::move(onClick)),
          isActive_(std::move(isActive)) {}
    void draw(sf::RenderTarget& target, const sf::Font& font) override;
    bool handleEvent(const sf::Event& event) override;

private:
    sf::FloatRect rect_;
    LabelFn label_;
    std::function<void()> onClick_;
    std::function<bool()> isActive_;
    bool hovered_ = false;
};

class Slider : public Widget {
public:
    using Format = std::function<std::string(double)>;
    Slider(sf::FloatRect rect, double* value, double minValue, double maxValue, bool logScale,
           Format format, std::function<void()> onChange = nullptr)
        : rect_(rect), value_(value), min_(minValue), max_(maxValue), log_(logScale),
          format_(std::move(format)), onChange_(std::move(onChange)) {}
    void draw(sf::RenderTarget& target, const sf::Font& font) override;
    bool handleEvent(const sf::Event& event) override;

private:
    sf::FloatRect track() const;
    double toFraction(double v) const;
    double fromFraction(double f) const;
    void setFromMouse(float mouseX);

    sf::FloatRect rect_;
    double* value_;
    double min_, max_;
    bool log_;
    Format format_;
    std::function<void()> onChange_;
    bool dragging_ = false;
};

class Checkbox : public Widget {
public:
    Checkbox(sf::FloatRect rect, std::string label, bool* value,
             std::function<void()> onChange = nullptr)
        : rect_(rect), label_(std::move(label)), value_(value), onChange_(std::move(onChange)) {}
    void draw(sf::RenderTarget& target, const sf::Font& font) override;
    bool handleEvent(const sf::Event& event) override;

private:
    sf::FloatRect rect_;
    std::string label_;
    bool* value_;
    std::function<void()> onChange_;
};

// Набор виджетов с «курсором» вертикальной раскладки.
class Panel {
public:
    void clear(float left, float top, float width);
    float cursorY() const { return y_; }
    void skip(float dy) { y_ += dy; }

    void header(const std::string& text);
    void button(const Button::LabelFn& label, std::function<void()> onClick,
                std::function<bool()> isActive = nullptr);
    // Несколько кнопок в один ряд.
    void buttonRow(const std::vector<std::pair<Button::LabelFn, std::function<void()>>>& buttons);
    void slider(double* value, double minValue, double maxValue, bool logScale,
                Slider::Format format, std::function<void()> onChange = nullptr);
    void checkbox(const std::string& label, bool* value, std::function<void()> onChange = nullptr);
    // Два флажка в строку.
    void checkboxPair(const std::string& l1, bool* v1, const std::string& l2, bool* v2);

    void draw(sf::RenderTarget& target, const sf::Font& font);
    bool handleEvent(const sf::Event& event);

private:
    std::vector<std::unique_ptr<Widget>> widgets_;
    float left_ = 0.f, y_ = 0.f, width_ = 0.f;
};

}  // namespace ui
