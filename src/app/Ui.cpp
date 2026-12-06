// Ui.cpp
#include "Ui.h"

#include <algorithm>
#include <cmath>

namespace ui {

namespace {
// Размеры раскладки (пиксели)
constexpr float kButtonHeight = 28.f;
constexpr float kSliderHeight = 40.f;
constexpr float kCheckboxHeight = 22.f;
constexpr float kHeaderHeight = 26.f;
constexpr float kGap = 5.f;
constexpr float kBoxSize = 14.f;
constexpr unsigned kFontSize = 14;
constexpr unsigned kHeaderFontSize = 13;

// Цвета
const sf::Color kText(230, 232, 238);
const sf::Color kTextDim(150, 156, 170);
const sf::Color kButton(58, 64, 80);
const sf::Color kButtonHover(78, 86, 108);
const sf::Color kButtonActive(196, 46, 74);
const sf::Color kTrack(48, 52, 64);
const sf::Color kTrackFill(196, 46, 74);
const sf::Color kKnob(240, 240, 245);

bool contains(const sf::FloatRect& r, int x, int y) {
    return r.contains(static_cast<float>(x), static_cast<float>(y));
}

void drawText(sf::RenderTarget& target, const sf::Font& font, const std::string& s,
              sf::Vector2f pos, unsigned size, sf::Color color, bool center = false,
              float centerWidth = 0.f) {
    sf::Text text(utf8(s), font, size);
    text.setFillColor(color);
    if (center) {
        const sf::FloatRect b = text.getLocalBounds();
        pos.x += (centerWidth - b.width) * 0.5f - b.left;
    }
    text.setPosition(std::round(pos.x), std::round(pos.y));
    target.draw(text);
}
}  // namespace

sf::String utf8(const std::string& s) { return sf::String::fromUtf8(s.begin(), s.end()); }

// Header
void Header::draw(sf::RenderTarget& target, const sf::Font& font) {
    drawText(target, font, text_, pos_, kHeaderFontSize, kTextDim);
}

// Button
void Button::draw(sf::RenderTarget& target, const sf::Font& font) {
    sf::RectangleShape box({rect_.width, rect_.height});
    box.setPosition(rect_.left, rect_.top);
    const bool active = isActive_ && isActive_();
    box.setFillColor(active ? kButtonActive : (hovered_ ? kButtonHover : kButton));
    target.draw(box);
    drawText(target, font, label_(), {rect_.left, rect_.top + 5.f}, kFontSize, kText, true,
             rect_.width);
}

bool Button::handleEvent(const sf::Event& event) {
    if (event.type == sf::Event::MouseMoved) {
        hovered_ = contains(rect_, event.mouseMove.x, event.mouseMove.y);
        return false;
    }
    if (event.type == sf::Event::MouseButtonPressed &&
        event.mouseButton.button == sf::Mouse::Left &&
        contains(rect_, event.mouseButton.x, event.mouseButton.y)) {
        if (onClick_) onClick_();
        return true;
    }
    return false;
}

// Slider
sf::FloatRect Slider::track() const {
    return {rect_.left + 6.f, rect_.top + 24.f, rect_.width - 12.f, 6.f};
}

double Slider::toFraction(double v) const {
    if (log_) return std::log(v / min_) / std::log(max_ / min_);
    return (v - min_) / (max_ - min_);
}

double Slider::fromFraction(double f) const {
    f = std::min(1.0, std::max(0.0, f));
    if (log_) return min_ * std::pow(max_ / min_, f);
    return min_ + f * (max_ - min_);
}

void Slider::setFromMouse(float mouseX) {
    const sf::FloatRect t = track();
    *value_ = fromFraction((mouseX - t.left) / t.width);
    if (onChange_) onChange_();
}

void Slider::draw(sf::RenderTarget& target, const sf::Font& font) {
    drawText(target, font, format_(*value_), {rect_.left, rect_.top}, kFontSize, kText);
    const sf::FloatRect t = track();
    sf::RectangleShape bg({t.width, t.height});
    bg.setPosition(t.left, t.top);
    bg.setFillColor(kTrack);
    target.draw(bg);
    const float frac = static_cast<float>(std::min(1.0, std::max(0.0, toFraction(*value_))));
    sf::RectangleShape fill({t.width * frac, t.height});
    fill.setPosition(t.left, t.top);
    fill.setFillColor(kTrackFill);
    target.draw(fill);
    sf::CircleShape knob(7.f);
    knob.setOrigin(7.f, 7.f);
    knob.setPosition(t.left + t.width * frac, t.top + t.height * 0.5f);
    knob.setFillColor(kKnob);
    target.draw(knob);
}

bool Slider::handleEvent(const sf::Event& event) {
    if (event.type == sf::Event::MouseButtonPressed && event.mouseButton.button == sf::Mouse::Left) {
        sf::FloatRect hit = track();
        hit.top -= 10.f;
        hit.height += 20.f;
        if (contains(hit, event.mouseButton.x, event.mouseButton.y)) {
            dragging_ = true;
            setFromMouse(static_cast<float>(event.mouseButton.x));
            return true;
        }
    } else if (event.type == sf::Event::MouseMoved && dragging_) {
        setFromMouse(static_cast<float>(event.mouseMove.x));
        return true;
    } else if (event.type == sf::Event::MouseButtonReleased && dragging_) {
        dragging_ = false;
        return true;
    }
    return false;
}

// Checkbox
void Checkbox::draw(sf::RenderTarget& target, const sf::Font& font) {
    sf::RectangleShape box({kBoxSize, kBoxSize});
    box.setPosition(rect_.left, rect_.top + 3.f);
    box.setFillColor(*value_ ? kButtonActive : kTrack);
    box.setOutlineThickness(1.f);
    box.setOutlineColor(kTextDim);
    target.draw(box);
    if (*value_) {
        sf::Vertex tick[3] = {
            sf::Vertex({rect_.left + 3.f, rect_.top + 10.f}, kText),
            sf::Vertex({rect_.left + 6.f, rect_.top + 14.f}, kText),
            sf::Vertex({rect_.left + 12.f, rect_.top + 5.f}, kText)};
        target.draw(tick, 3, sf::LineStrip);
    }
    drawText(target, font, label_, {rect_.left + kBoxSize + 7.f, rect_.top + 1.f}, kFontSize, kText);
}

bool Checkbox::handleEvent(const sf::Event& event) {
    if (event.type == sf::Event::MouseButtonPressed &&
        event.mouseButton.button == sf::Mouse::Left &&
        contains(rect_, event.mouseButton.x, event.mouseButton.y)) {
        *value_ = !*value_;
        if (onChange_) onChange_();
        return true;
    }
    return false;
}

// Panel
void Panel::clear(float left, float top, float width) {
    widgets_.clear();
    left_ = left;
    y_ = top;
    width_ = width;
}

void Panel::header(const std::string& text) {
    y_ += 6.f;
    widgets_.emplace_back(new Header({left_, y_}, text));
    y_ += kHeaderHeight - 6.f;
}

void Panel::button(const Button::LabelFn& label, std::function<void()> onClick,
                   std::function<bool()> isActive) {
    widgets_.emplace_back(new Button({left_, y_, width_, kButtonHeight}, label, std::move(onClick),
                                     std::move(isActive)));
    y_ += kButtonHeight + kGap;
}

void Panel::buttonRow(
    const std::vector<std::pair<Button::LabelFn, std::function<void()>>>& buttons) {
    const float count = static_cast<float>(buttons.size());
    const float w = (width_ - kGap * (count - 1.f)) / count;
    float x = left_;
    for (const auto& b : buttons) {
        widgets_.emplace_back(new Button({x, y_, w, kButtonHeight}, b.first, b.second));
        x += w + kGap;
    }
    y_ += kButtonHeight + kGap;
}

void Panel::slider(double* value, double minValue, double maxValue, bool logScale,
                   Slider::Format format, std::function<void()> onChange) {
    widgets_.emplace_back(new Slider({left_, y_, width_, kSliderHeight}, value, minValue, maxValue,
                                     logScale, std::move(format), std::move(onChange)));
    y_ += kSliderHeight;
}

void Panel::checkbox(const std::string& label, bool* value, std::function<void()> onChange) {
    widgets_.emplace_back(new Checkbox({left_, y_, width_, kCheckboxHeight}, label, value,
                                       std::move(onChange)));
    y_ += kCheckboxHeight;
}

void Panel::checkboxPair(const std::string& l1, bool* v1, const std::string& l2, bool* v2) {
    const float half = width_ * 0.5f;
    widgets_.emplace_back(new Checkbox({left_, y_, half, kCheckboxHeight}, l1, v1));
    widgets_.emplace_back(new Checkbox({left_ + half, y_, half, kCheckboxHeight}, l2, v2));
    y_ += kCheckboxHeight;
}

void Panel::draw(sf::RenderTarget& target, const sf::Font& font) {
    for (auto& w : widgets_) w->draw(target, font);
}

bool Panel::handleEvent(const sf::Event& event) {
    bool consumed = false;
    // Важно: панель может пересобраться внутри onClick, поэтому прерываемся сразу.
    for (size_t i = 0; i < widgets_.size(); ++i) {
        if (widgets_[i]->handleEvent(event)) {
            consumed = true;
            if (event.type == sf::Event::MouseButtonPressed) break;
        }
    }
    return consumed;
}

}  // namespace ui
