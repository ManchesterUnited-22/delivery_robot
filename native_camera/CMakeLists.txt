cmake_minimum_required(VERSION 3.16)

project(DeliveryDualView LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(gz-gui8 REQUIRED)
find_package(gz-rendering8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

find_package(
    gz-plugin2 REQUIRED
    COMPONENTS register
)

find_package(
    Qt5 REQUIRED
    COMPONENTS
    Core
    Gui
    Qml
    Quick
    QuickControls2
)

find_package(tinyxml2 REQUIRED)
find_package(Threads REQUIRED)

add_library(
    DeliveryDualView SHARED
    DeliveryDualView.cc
    DeliveryDualView.qrc
)

target_link_libraries(
    DeliveryDualView PRIVATE

    gz-gui8::gz-gui8
    gz-rendering8::gz-rendering8
    gz-transport13::core
    gz-msgs10::gz-msgs10
    gz-plugin2::register

    Qt5::Core
    Qt5::Gui
    Qt5::Qml
    Qt5::Quick
    Qt5::QuickControls2

    tinyxml2::tinyxml2

    Threads::Threads
)

install(
    TARGETS DeliveryDualView
    LIBRARY DESTINATION .
)