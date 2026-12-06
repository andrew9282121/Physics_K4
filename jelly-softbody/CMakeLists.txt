cmake_minimum_required(VERSION 3.16)
project(JellySoftBody LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

# SFML: по умолчанию CMake сам скачает и соберёт SFML 2.6.2 (нужен интернет при первой сборке).
# Чтобы использовать уже установленную SFML: -DJELLY_FETCH_SFML=OFF -DSFML_DIR=<путь>/lib/cmake/SFML
option(JELLY_FETCH_SFML "Download and build SFML 2.6.2 automatically" ON)
if(JELLY_FETCH_SFML)
    include(FetchContent)
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
    set(SFML_BUILD_AUDIO OFF CACHE BOOL "" FORCE)
    set(SFML_BUILD_NETWORK OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(SFML
        GIT_REPOSITORY https://github.com/SFML/SFML.git
        GIT_TAG 2.6.2
        GIT_SHALLOW ON)
    FetchContent_MakeAvailable(SFML)
else()
    find_package(SFML 2.5 COMPONENTS graphics window system REQUIRED)
endif()

if(MSVC)
    add_compile_options(/utf-8 /W4)   # исходники в UTF-8 — иначе кириллица «поедет»
else()
    add_compile_options(-Wall -Wextra)
endif()

# Физическое ядро — без SFML, его же используют эксперименты.
add_library(jelly_physics STATIC
    src/physics/SoftBody.cpp
    src/physics/Platform.cpp
    src/physics/Simulation.cpp)
target_include_directories(jelly_physics PUBLIC src)

# Интерактивное приложение
add_executable(jelly
    src/main.cpp
    src/app/App.cpp
    src/app/Camera.cpp
    src/app/Renderer.cpp
    src/app/Ui.cpp)
target_link_libraries(jelly PRIVATE jelly_physics sfml-graphics sfml-window sfml-system)
add_custom_command(TARGET jelly POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_SOURCE_DIR}/assets $<TARGET_FILE_DIR:jelly>/assets)

# Численные эксперименты для отчёта (консоль, пишет CSV в папку results/)
add_executable(jelly_experiments tools/experiments.cpp)
target_link_libraries(jelly_experiments PRIVATE jelly_physics)

# Графики для отчёта из CSV опытов (SVG, без сторонних библиотек)
add_executable(jelly_plots tools/plots.cpp)
