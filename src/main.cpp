// main.cpp: точка входа.
//   jelly                 - обычный интерактивный режим
//   jelly --demo          - автоматический показ всех сцен (для защиты)
//   jelly --demo <папка>  - то же, но каждый кадр сохраняется в PNG (для видео)
#include <string>

#include "app/App.h"

int main(int argc, char** argv) {
    bool demo = false;
    std::string frameDir;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--demo") {
            demo = true;
            if (i + 1 < argc) frameDir = argv[++i];
        }
    }
    App app(demo, frameDir);
    return app.run();
}
