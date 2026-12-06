// plots.cpp: графики SVG из CSV, которые пишет jelly_experiments.
// Запуск: jelly_plots [папка с CSV = results] [папка для картинок = docs/img]
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

    // Таблица CSV: заголовок + строки как текст.
    struct Csv {
        std::vector<std::string> header;
        std::vector<std::vector<std::string>> rows;

        int col(const std::string& name) const {
            for (size_t i = 0; i < header.size(); ++i)
                if (header[i] == name) return static_cast<int>(i);
            std::fprintf(stderr, "нет столбца %s\n", name.c_str());
            return 0;
        }
        double num(size_t row, const std::string& name) const { return std::stod(rows[row][col(name)]); }
        const std::string& str(size_t row, const std::string& name) const { return rows[row][col(name)]; }
    };

    std::vector<std::string> splitLine(const std::string& line) {
        std::vector<std::string> out;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) out.push_back(cell);
        return out;
    }

    bool readCsv(const std::string& path, Csv& csv) {
        std::ifstream in(path);
        if (!in) {
            std::fprintf(stderr, "не открыть %s\n", path.c_str());
            return false;
        }
        std::string line;
        std::getline(in, line);
        csv.header = splitLine(line);
        while (std::getline(in, line))
            if (!line.empty()) csv.rows.push_back(splitLine(line));
        return true;
    }

    // Число с десятичной запятой: 0.25 -> «0,25», 2 -> «2».
    std::string fmt(double v) {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%g", v);
        std::string s = buf;
        std::replace(s.begin(), s.end(), '.', ',');
        return s;
    }

    struct Series {
        std::string label;
        std::string color;
        std::vector<double> x, y;
        bool markers = false;
    };

    struct Axis {
        double min = 0, max = 1;
        bool log = false;
        std::vector<double> ticks;  // если пусто - подбираются сами
        std::string label;
    };

    class Chart {
    public:
        Chart(int w, int h, std::string title) : w_(w), h_(h), title_(std::move(title)) {}

        Axis x, y;
        std::vector<Series> series;
        bool legendLeft = false;  // легенда в левом верхнем углу вместо правого

        void save(const std::string& path) {
            if (x.ticks.empty()) x.ticks = autoTicks(x);
            if (y.ticks.empty()) y.ticks = autoTicks(y);
            std::ostringstream s;
            s << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << w_ << "\" height=\"" << h_
                << "\" viewBox=\"0 0 " << w_ << ' ' << h_ << "\" font-family=\"DejaVu Sans, Arial, sans-serif\">\n";
            s << "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n";
            s << "<defs><clipPath id=\"plot\"><rect x=\"" << left_ << "\" y=\"" << top_ << "\" width=\""
                << plotW() << "\" height=\"" << plotH() << "\"/></clipPath></defs>\n";

            // Сетка и подписи делений
            for (double t : x.ticks) {
                const double px = mapX(t);
                s << line(px, top_, px, top_ + plotH(), "#e6e6e6", 1.2);
                s << text(px, top_ + plotH() + 30, fmt(t), 24, "#666666", "middle");
            }
            for (double t : y.ticks) {
                const double py = mapY(t);
                s << line(left_, py, left_ + plotW(), py, "#e6e6e6", 1.2);
                s << text(left_ - 10, py + 8, fmt(t), 24, "#666666", "end");
            }
            // Оси слева и снизу
            s << line(left_, top_, left_, top_ + plotH(), "#999999", 1.5);
            s << line(left_, top_ + plotH(), left_ + plotW(), top_ + plotH(), "#999999", 1.5);

            // Данные
            s << "<g clip-path=\"url(#plot)\">\n";
            for (const Series& sr : series) {
                s << "<polyline fill=\"none\" stroke=\"" << sr.color << "\" stroke-width=\"3.5\" "
                    << "stroke-linejoin=\"round\" points=\"";
                for (size_t i = 0; i < sr.x.size(); ++i) s << mapX(sr.x[i]) << ',' << mapY(sr.y[i]) << ' ';
                s << "\"/>\n";
                if (sr.markers)
                    for (size_t i = 0; i < sr.x.size(); ++i)
                        s << "<circle cx=\"" << mapX(sr.x[i]) << "\" cy=\"" << mapY(sr.y[i])
                        << "\" r=\"9\" fill=\"" << sr.color << "\"/>\n";
            }
            s << "</g>\n";

            // Заголовок и подписи осей
            s << text(left_, 42, title_, 29, "#191919", "start");
            s << text(left_ + plotW() / 2, h_ - 14, x.label, 26, "#191919", "middle");
            s << "<text transform=\"translate(30," << top_ + plotH() / 2 << ") rotate(-90)\" font-size=\"26\" "
                << "fill=\"#191919\" text-anchor=\"middle\">" << y.label << "</text>\n";

            // Легенда
            const double lx = legendLeft ? left_ + 110 : left_ + plotW() - 400;
            double ly = top_ + 26;
            for (const Series& sr : series) {
                s << line(lx, ly, lx + 50, ly, sr.color, 4);
                if (sr.markers) s << "<circle cx=\"" << lx + 25 << "\" cy=\"" << ly << "\" r=\"9\" fill=\"" << sr.color << "\"/>\n";
                s << text(lx + 64, ly + 9, sr.label, 24, "#191919", "start");
                ly += 38;
            }
            s << "</svg>\n";

            std::ofstream out(path);
            out << s.str();
            std::printf("  %s\n", path.c_str());
        }

    private:
        int w_, h_;
        std::string title_;
        double left_ = 115, top_ = 62, right_ = 30, bottom_ = 95;

        double plotW() const { return w_ - left_ - right_; }
        double plotH() const { return h_ - top_ - bottom_; }

        static double frac(const Axis& a, double v) {
            if (a.log) return (std::log(v) - std::log(a.min)) / (std::log(a.max) - std::log(a.min));
            return (v - a.min) / (a.max - a.min);
        }
        double mapX(double v) const { return left_ + frac(x, v) * plotW(); }
        double mapY(double v) const { return top_ + (1.0 - frac(y, v)) * plotH(); }

        // «Круглый» шаг сетки: 1, 2 или 5 × 10^n, примерно 6 делений.
        static std::vector<double> autoTicks(const Axis& a) {
            const double raw = (a.max - a.min) / 6.0;
            const double p = std::pow(10.0, std::floor(std::log10(raw)));
            const double step = raw / p < 1.5 ? p : raw / p < 3.5 ? 2 * p : 5 * p;
            std::vector<double> t;
            for (double v = std::ceil(a.min / step) * step; v <= a.max + 1e-9; v += step)
                t.push_back(std::fabs(v) < 1e-12 ? 0.0 : v);
            return t;
        }

        static std::string line(double x1, double y1, double x2, double y2, const std::string& c, double w) {
            std::ostringstream s;
            s << "<line x1=\"" << x1 << "\" y1=\"" << y1 << "\" x2=\"" << x2 << "\" y2=\"" << y2
                << "\" stroke=\"" << c << "\" stroke-width=\"" << w << "\"/>\n";
            return s.str();
        }
        static std::string text(double x, double y, const std::string& t, int size, const std::string& c,
            const char* anchor) {
            std::ostringstream s;
            s << "<text x=\"" << x << "\" y=\"" << y << "\" font-size=\"" << size << "\" fill=\"" << c
                << "\" text-anchor=\"" << anchor << "\">" << t << "</text>\n";
            return s.str();
        }
    };

    const char* kBlue = "#257de0";
    const char* kOrange = "#f47230";
    const char* kGreen = "#00b894";

    // 1. Растяжение: удлинение от жёсткости, с сохранением объёма и без
    void plotStretch(const std::string& in, const std::string& out) {
        Csv d;
        if (!readCsv(in + "/stretch.csv", d)) return;
        Chart c(1050, 630, "Растяжение силой F = 5 Н: Δh ∝ 1/k");
        c.x = { 25, 560, true, {30, 60, 120, 240, 480}, "жёсткость пружин k, Н/м" };
        c.y = { 0.38, 10, true, {0.5, 1, 2, 4, 8}, "удлинение Δh, мм" };
        Series a{ "без сохранения объёма", kBlue, {}, {}, true }, b{ "с сохранением объёма", kOrange, {}, {}, true };
        for (size_t i = 0; i < d.rows.size(); ++i) {
            Series& s = d.str(i, "volume") == "1" ? b : a;
            s.x.push_back(d.num(i, "k"));
            s.y.push_back(d.num(i, "dh_mm"));
        }
        c.series = { a, b };
        c.save(out + "/stretch.svg");
    }

    // 2. Колебания после толчка при двух значениях демпфирования
    void plotWobble(const std::string& in, const std::string& out) {
        Csv d;
        if (!readCsv(in + "/wobble_series.csv", d)) return;
        Chart c(1200, 630, "Колебания после толчка: T ≈ 0,29 с (ν ≈ 3,45 Гц), k = 60 Н/м");
        c.x = { 0, 2.6, false, {}, "время после толчка, с" };
        c.y = { -35, 35, false, {-30, -20, -10, 0, 10, 20, 30}, "сдвиг верха, мм" };
        std::map<std::string, Series> by;
        by["0.02"] = { "ζ = 0,02", kBlue, {}, {}, false };
        by["0.2"] = { "ζ = 0,2", kOrange, {}, {}, false };
        for (size_t i = 0; i < d.rows.size(); ++i) {
            auto it = by.find(d.str(i, "zeta"));
            if (it == by.end()) continue;
            it->second.x.push_back(d.num(i, "t"));
            it->second.y.push_back(d.num(i, "shear_mm"));
        }
        c.series = { by["0.02"], by["0.2"] };
        c.save(out + "/wobble.svg");
    }

    // 3. Полная энергия без потерь: полуявный и явный Эйлер
    void plotIntegrators(const std::string& in, const std::string& out) {
        Csv d;
        if (!readCsv(in + "/integrators.csv", d)) return;
        Chart c(1050, 630, "Без демпфирования, b = 0, Δt = 0,5 мс");
        c.x = { 0, 2.1, false, {0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 1.75, 2}, "время, с" };
        c.y = { 0.6, 1.4, false, {0.6, 0.7, 0.8, 0.9, 1, 1.1, 1.2, 1.3, 1.4}, "полная энергия, Дж" };
        c.legendLeft = true;
        Series semi{ "полуявный (симплектический) Эйлер", kBlue, {}, {}, false };
        Series expl{ "явный Эйлер", kOrange, {}, {}, false };
        double t0Semi = -1, t0Expl = -1;
        for (size_t i = 0; i < d.rows.size(); ++i) {
            const bool isSemi = d.str(i, "method") == "semi";
            double& t0 = isSemi ? t0Semi : t0Expl;
            if (t0 < 0) t0 = d.num(i, "t");
            Series& s = isSemi ? semi : expl;
            s.x.push_back(d.num(i, "t") - t0);
            s.y.push_back(std::min(d.num(i, "energy_J"), 10.0));  // явный улетает в бесконечность
        }
        c.series = { semi, expl };
        c.save(out + "/integrators.svg");
    }

    // 4. Падение с 30 см: высота желе и зазор до тарелки
    void plotDrop(const std::string& in, const std::string& out) {
        Csv d;
        if (!readCsv(in + "/drop_series.csv", d)) return;
        Chart c(1050, 630, "Падение с 30 см, k = 60 Н/м");
        c.x = { 0, 1.5, false, {0, 0.2, 0.4, 0.6, 0.8, 1, 1.2, 1.4}, "время, с" };
        c.y = { -10, 310, false, {0, 50, 100, 150, 200, 250, 300}, "мм" };
        Series h{ "высота желе", kBlue, {}, {}, false };
        Series g{ "высота низа над тарелкой", kOrange, {}, {}, false };
        for (size_t i = 0; i < d.rows.size(); ++i) {
            const double t = d.num(i, "t");
            if (t > 1.5) break;
            h.x.push_back(t);
            h.y.push_back(d.num(i, "height") * 1000);
            g.x.push_back(t);
            g.y.push_back(d.num(i, "gap") * 1000);
        }
        c.series = { h, g };
        c.save(out + "/drop.svg");
    }

    // 5. Критический шаг от жёсткости: опыт и оценка 2/ω_max
    void plotStability(const std::string& in, const std::string& out) {
        Csv d;
        if (!readCsv(in + "/stability.csv", d)) return;
        Chart c(1050, 630, "Граница устойчивости: Δt_кр ∝ 1/√k");
        c.x = { 48, 1200, true, {60, 240, 960}, "k, Н/м" };
        c.y = { 0.13, 9, true, {0.2, 0.5, 1, 2, 4}, "критический шаг Δt, мс" };
        Series semi{ "полуявный Эйлер (опыт)", kBlue, {}, {}, true };
        Series est{ "оценка 2/ω_max", kOrange, {}, {}, true };
        Series expl{ "явный Эйлер (опыт)", kGreen, {}, {}, true };
        for (size_t i = 0; i < d.rows.size(); ++i) {
            if (d.str(i, "zeta") != "0.04") continue;
            const double k = d.num(i, "k");
            semi.x.push_back(k), semi.y.push_back(d.num(i, "semi_implicit_ms"));
            est.x.push_back(k), est.y.push_back(d.num(i, "estimate_ms"));
            expl.x.push_back(k), expl.y.push_back(d.num(i, "explicit_ms"));
        }
        c.series = { semi, est, expl };
        c.save(out + "/stability.svg");
    }

}  // namespace

int main(int argc, char** argv) {
    const std::string in = argc > 1 ? argv[1] : "results";
    const std::string out = argc > 2 ? argv[2] : "docs/img";
    std::printf("Графики из %s в %s:\n", in.c_str(), out.c_str());
    plotStretch(in, out);
    plotWobble(in, out);
    plotIntegrators(in, out);
    plotDrop(in, out);
    plotStability(in, out);
    return 0;
}