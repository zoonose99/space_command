cmake_minimum_required(VERSION 3.20)

project(space_command
    VERSION 0.1.0
    DESCRIPTION "A terminal-driven starship systems simulation"
    LANGUAGES CXX
)

include(CTest)
find_package(Threads REQUIRED)

option(SPACE_COMMAND_BUILD_DOCS "Enable the Doxygen documentation target" OFF)
if(SPACE_COMMAND_BUILD_DOCS)
    find_package(Doxygen REQUIRED COMPONENTS dot)
    add_custom_target(space_command_docs
        COMMAND Doxygen::doxygen "${CMAKE_CURRENT_SOURCE_DIR}/Doxyfile"
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        COMMENT "Generating Space Command HTML and XML documentation"
        VERBATIM
        SOURCES
            Doxyfile
            README.md
            docs/README.md
    )
endif()

if(MSVC)
    add_compile_options(/W4 /permissive-)
else()
    add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion)
endif()

add_library(space_command_core
    src/branch_registry.cpp
    src/command_line.cpp
    src/command_processor.cpp
    src/component_schema.cpp
    src/console.cpp
    src/console_command_queue.cpp
    src/electrical_network_solver.cpp
    src/fission_solver.cpp
    src/node_registry.cpp
    src/propulsion_engine_controller.cpp
    src/ship.cpp
    src/simulation_pipeline.cpp
    src/thermal_network_solver.cpp
)
target_include_directories(space_command_core PUBLIC include)
target_compile_features(space_command_core PUBLIC cxx_std_20)

add_executable(space_command src/main.cpp)
target_link_libraries(space_command PRIVATE space_command_core Threads::Threads)

if(BUILD_TESTING)
    add_executable(space_command_tests tests/space_command_tests.cpp)
    target_link_libraries(space_command_tests PRIVATE space_command_core)
    add_test(NAME space_command_tests COMMAND space_command_tests)
endif()
