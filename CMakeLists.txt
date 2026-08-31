cmake_minimum_required(VERSION 3.16)

if(ESP_PLATFORM)
    # Build as an ESP-IDF component (header-only library)
    idf_component_register(
        INCLUDE_DIRS "src"
    )
else()
    project(codec-ac3)

    set(CMAKE_CXX_STANDARD 14)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)

    add_library(codec-ac3 INTERFACE)
    target_include_directories(codec-ac3 INTERFACE src)

    enable_testing()
    add_subdirectory(tests/unit)
    add_subdirectory(tests/decode-sample)
endif()
