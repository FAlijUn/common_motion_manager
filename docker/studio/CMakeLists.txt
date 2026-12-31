cmake_minimum_required(VERSION 3.22)
project(mujoco_studio_runtime LANGUAGES C CXX)

# The Linux release ships Studio headers and the Filament runtime, but no App
# library. Build the desktop app without its standalone main or flag parser.
find_package(mujoco 4.2.0 EXACT CONFIG REQUIRED HINTS /opt/mujoco)
get_filename_component(sdk "${mujoco_DIR}/../../.." ABSOLUTE)
find_library(filament mujoco_filament REQUIRED PATHS "${sdk}/lib" NO_DEFAULT_PATH)
find_library(webp webp REQUIRED)
include(FetchContent)
function(studio_source name repo revision checksum)
  FetchContent_Declare(${name}
    URL "https://codeload.github.com/${repo}/tar.gz/${revision}"
    URL_HASH "SHA256=${checksum}")
  FetchContent_Populate(${name})
  set(${name}_SOURCE_DIR "${${name}_SOURCE_DIR}" PARENT_SCOPE)
endfunction()

# Match the dependency revisions in MuJoCo 4.2.0 cmake/third_party_deps.
studio_source(studio_src google-deepmind/mujoco refs/tags/4.2.0
  b0cb9ba06c00a66ae0b58b86d1ac5558b2b0973f6e84dacba130266da8dbd695)
studio_source(imgui ocornut/imgui b48d1afbe8ee8b238e2961dc363a949dd7304e23
  747c5a465a05c4ef5b4a09e2e0e3d0ce2bc76b31420f0f5af33df470907cf893)
studio_source(implot epezent/implot 524f9fcd48d76c13fdf94c5ffbba8787a1ff7e39
  1a8f01f7676070b98af8316eb91b02f462c0c613343b8ba847ddfce363b9b9df)
studio_source(sdl libsdl-org/SDL e64034952b2a8f8356895b56aa06645382395a18
  762ca73851b4964a4d91e307205a4e3421aa77c322c79ff1076019c710a1bec1)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(SDL_STATIC ON CACHE BOOL "")
set(SDL_SHARED OFF CACHE BOOL "")
set(SDL_AUDIO OFF CACHE BOOL "")
set(SDL_OPENGL OFF CACHE BOOL "")
set(SDL_OPENGLES OFF CACHE BOOL "")
set(SDL_WAYLAND OFF CACHE BOOL "")
set(SDL_TEST OFF CACHE BOOL "")
add_subdirectory("${sdl_SOURCE_DIR}" sdl EXCLUDE_FROM_ALL)

# Compile the C++ wrappers with the same libstdc++ ABI as ROS. Keep them local
# to this DSO and use the SDK's C API for the Filament engine.
file(GLOB support "${studio_src_SOURCE_DIR}/src/render/filament/support/*.cc")
add_library(studio_support STATIC ${support})
file(GLOB platform "${studio_src_SOURCE_DIR}/studio/*/*.cc")
list(FILTER platform EXCLUDE REGEX "(_test|/file_dialog|/file_dialog_win)\\.cc$")
add_library(mujoco_studio SHARED ${platform}
  ${studio_src_SOURCE_DIR}/studio/app.cc
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_demo.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/misc/cpp/imgui_stdlib.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl2.cpp
  ${implot_SOURCE_DIR}/implot.cpp
  ${implot_SOURCE_DIR}/implot_demo.cpp
  ${implot_SOURCE_DIR}/implot_items.cpp)
foreach(target studio_support mujoco_studio)
  target_compile_features(${target} PRIVATE cxx_std_20)
  target_include_directories(${target} PRIVATE ${studio_src_SOURCE_DIR} ${studio_src_SOURCE_DIR}/src
    ${imgui_SOURCE_DIR} ${implot_SOURCE_DIR})
  target_link_libraries(${target} PRIVATE mujoco::mujoco)
endforeach()
target_link_libraries(mujoco_studio PRIVATE studio_support SDL2::SDL2-static ${filament} ${webp})
target_link_options(mujoco_studio PRIVATE -Wl,--exclude-libs,ALL -Wl,-z,defs)
set_target_properties(mujoco_studio PROPERTIES INSTALL_RPATH "$ORIGIN")
install(TARGETS mujoco_studio LIBRARY DESTINATION lib)
install(DIRECTORY "${sdk}/bin/assets/" DESTINATION lib/assets FILES_MATCHING PATTERN "*.ttf")
