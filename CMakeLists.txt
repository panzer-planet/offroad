cmake_minimum_required(VERSION 3.24)
project(offroad CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)

# A build to share (tools/package.py): the C++ runtime linked in, so it runs without Visual C++ Redistributable.
option(OFFROAD_STATIC_RUNTIME "MSVC: link the C++ runtime statically (/MT)" OFF)
if(OFFROAD_STATIC_RUNTIME)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
  set(USE_MSVC_RUNTIME_LIBRARY_DLL OFF CACHE BOOL "" FORCE) # glfw's
endif()

set(BGFX_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BGFX_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BGFX_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(bgfx
  GIT_REPOSITORY https://github.com/bkaradzic/bgfx.cmake
  GIT_TAG v1.166.9546-589
  GIT_SHALLOW TRUE)

set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(glfw
  GIT_REPOSITORY https://github.com/glfw/glfw
  GIT_TAG 3.4
  GIT_SHALLOW TRUE)

set(DOUBLE_PRECISION ON CACHE BOOL "" FORCE) # 64 km maps: positions in doubles, see NOTES.md (Cape Peninsula)
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(USE_STATIC_MSVC_RUNTIME_LIBRARY ${OFFROAD_STATIC_RUNTIME} CACHE BOOL "" FORCE) # MSVC: Jolt's runtime, the same as the rest
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(jolt
  GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics
  GIT_TAG v5.6.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR Build)

# No CMakeLists upstream; we compile the sources we need below.
FetchContent_Declare(imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui
  GIT_TAG v1.92.9b
  GIT_SHALLOW TRUE)
FetchContent_Declare(implot
  GIT_REPOSITORY https://github.com/epezent/implot
  GIT_TAG v1.0
  GIT_SHALLOW TRUE)

# Single-header audio; SOURCE_SUBDIR points nowhere so only the sources are fetched, nothing is built.
FetchContent_Declare(miniaudio
  GIT_REPOSITORY https://github.com/mackron/miniaudio
  GIT_TAG 0.11.25
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR none)

FetchContent_MakeAvailable(bgfx glfw jolt imgui implot miniaudio)
# bgfx's Vulkan backend resolves (auto mips) a cube's face attachment as all six layers from that face, so faces 1-5
# run past the cube's 6 layers (validation errors, then the device lost: the probe). Clamped to the layers there are.
set(_vk ${bgfx_SOURCE_DIR}/bgfx/src/renderer_vk.cpp)
file(READ ${_vk} _vkSource)
string(REPLACE "\t\t\t? m_numSides\n\t\t\t: _numLayers" "\t\t\t? m_numSides - _layer\n\t\t\t: _numLayers" _vkPatched "${_vkSource}")
if(NOT _vkPatched STREQUAL _vkSource)
  file(WRITE ${_vk} "${_vkPatched}")
elseif(NOT _vkSource MATCHES "m_numSides - _layer")
  message(WARNING "bgfx's renderer_vk.cpp changed: the cube resolve patch no longer applies")
endif()
# bgfx's 4096 vertex and index buffers ran out on the cape's N1 (a mesh per building chunk within 2.5 km, one per grass
# and terrain cell), and a draw with the handle that failed crashed.
target_compile_definitions(bgfx PRIVATE BGFX_CONFIG_MAX_VERTEX_BUFFERS=16384 BGFX_CONFIG_MAX_INDEX_BUFFERS=16384)

if(MSVC) # our targets only (the deps above set their own); render.cpp's embedded shaders want /bigobj
  add_compile_options(/bigobj /utf-8)
  add_compile_definitions(NOMINMAX _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
endif()

add_library(imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp ${imgui_SOURCE_DIR}/imgui_draw.cpp ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${implot_SOURCE_DIR}/implot.cpp ${implot_SOURCE_DIR}/implot_items.cpp)
target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends ${implot_SOURCE_DIR})
target_include_directories(imgui PRIVATE $<TARGET_PROPERTY:glfw,INTERFACE_INCLUDE_DIRECTORIES>) # offroad links glfw

set(SHADER_OUT ${CMAKE_BINARY_DIR}/include/generated/shaders)
bgfx_compile_shaders(TYPE VERTEX SHADERS shaders/vs_lit.sc shaders/vs_tex.sc shaders/vs_shadow.sc shaders/vs_dust.sc shaders/vs_sky.sc shaders/vs_terrain.sc shaders/vs_foliage.sc shaders/vs_shadow_inst.sc shaders/vs_impostor.sc shaders/vs_grass.sc shaders/vs_water.sc shaders/vs_skin.sc shaders/vs_shadow_skin.sc
  VARYING_DEF ${CMAKE_SOURCE_DIR}/shaders/varying.def.sc OUTPUT_DIR ${SHADER_OUT} AS_HEADERS
  INCLUDE_DIRS ${bgfx_SOURCE_DIR}/bgfx/src ${CMAKE_SOURCE_DIR}/shaders)
bgfx_compile_shaders(TYPE FRAGMENT SHADERS shaders/fs_lit.sc shaders/fs_tex.sc shaders/fs_shadow.sc shaders/fs_dust.sc shaders/fs_barrier.sc shaders/fs_sky.sc shaders/fs_terrain.sc shaders/fs_foliage.sc shaders/fs_impostor.sc shaders/fs_grass.sc shaders/fs_tonemap.sc shaders/fs_bloom.sc shaders/fs_water.sc shaders/fs_skyview.sc shaders/fs_aerial.sc shaders/fs_clouds.sc shaders/fs_taa.sc shaders/fs_aodepth.sc shaders/fs_ao.sc shaders/fs_aofilter.sc shaders/fs_velocity.sc shaders/fs_motion.sc shaders/fs_dof.sc shaders/fs_flare.sc shaders/fs_glass.sc
  VARYING_DEF ${CMAKE_SOURCE_DIR}/shaders/varying.def.sc OUTPUT_DIR ${SHADER_OUT} AS_HEADERS
  INCLUDE_DIRS ${bgfx_SOURCE_DIR}/bgfx/src ${CMAKE_SOURCE_DIR}/shaders)
# bgfx only tracks the .sc file itself; rebuild the shaders when a shared include changes.
# APPEND goes to a command's first output: spirv, first of bgfx_compile_shaders' default profiles on every platform
# (the rest, metal or dxbc/dxil, come from the same command, so they rebuild with it).
foreach(SHADER fs_lit fs_tex fs_glass fs_sky fs_terrain fs_foliage fs_impostor fs_dust fs_grass vs_grass vs_foliage fs_water fs_skyview fs_aerial fs_clouds fs_aofilter)
  add_custom_command(OUTPUT ${SHADER_OUT}/spirv/${SHADER}.sc.bin.h APPEND DEPENDS ${CMAKE_SOURCE_DIR}/shaders/lighting.sh
    ${CMAKE_SOURCE_DIR}/shaders/grass.sh ${CMAKE_SOURCE_DIR}/shaders/wind.sh ${CMAKE_SOURCE_DIR}/shaders/atmosphere.sh ${CMAKE_SOURCE_DIR}/shaders/clouds.sh ${CMAKE_SOURCE_DIR}/shaders/ao.sh ${CMAKE_SOURCE_DIR}/shaders/sea.sh)
endforeach()
foreach(SHADER vs_skin vs_shadow_skin)
  add_custom_command(OUTPUT ${SHADER_OUT}/spirv/${SHADER}.sc.bin.h APPEND DEPENDS ${CMAKE_SOURCE_DIR}/shaders/skin.sh)
endforeach()

add_executable(offroad src/main.cpp src/audio.cpp src/buildings.cpp src/chassis.cpp src/course.cpp src/dust.cpp src/grass.cpp src/model.cpp src/proving.cpp src/render.cpp src/skinned.cpp src/animals.cpp src/photo.cpp src/marlene.cpp src/marlene_text.cpp src/control.cpp src/paths.cpp src/story.cpp src/departure.cpp src/walls.cpp
  src/roaddriver.cpp src/rut.cpp src/scenery.cpp src/settings.cpp src/sim.cpp src/sky.cpp src/terrain.cpp src/title.cpp src/ui.cpp src/world.cpp
  shaders/vs_lit.sc shaders/fs_lit.sc shaders/vs_tex.sc shaders/fs_tex.sc shaders/fs_glass.sc
  shaders/vs_shadow.sc shaders/fs_shadow.sc shaders/vs_dust.sc shaders/fs_dust.sc shaders/fs_barrier.sc shaders/vs_sky.sc shaders/fs_sky.sc
  shaders/vs_terrain.sc shaders/fs_terrain.sc shaders/vs_foliage.sc shaders/fs_foliage.sc shaders/vs_shadow_inst.sc
  shaders/vs_impostor.sc shaders/fs_impostor.sc shaders/vs_grass.sc shaders/fs_grass.sc shaders/fs_tonemap.sc shaders/fs_bloom.sc shaders/vs_water.sc shaders/fs_water.sc shaders/fs_skyview.sc shaders/fs_aerial.sc shaders/fs_clouds.sc shaders/fs_taa.sc shaders/fs_aodepth.sc shaders/fs_ao.sc shaders/fs_aofilter.sc shaders/fs_velocity.sc shaders/fs_motion.sc shaders/fs_dof.sc shaders/fs_flare.sc shaders/lighting.sh
  shaders/ao.sh shaders/grass.sh shaders/wind.sh shaders/atmosphere.sh shaders/clouds.sh shaders/sea.sh shaders/vs_skin.sc
  shaders/vs_shadow_skin.sc shaders/skin.sh)
# Prebuilt imgui shaders from the bgfx examples, so we don't compile our own.
target_include_directories(offroad PRIVATE ${CMAKE_BINARY_DIR}/include ${bgfx_SOURCE_DIR}/bgfx/examples/common
  ${bgfx_SOURCE_DIR}/bgfx/3rdparty ${miniaudio_SOURCE_DIR})
# The game's files, found at run time (src/paths.h): beside the executable in a packaged build, else in the source tree
# (vehicles and params there too, for hot reload while developing).
target_compile_definitions(offroad PRIVATE OFFROAD_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(offroad PRIVATE bgfx bimg_decode bimg bx glfw Jolt imgui)
if(WIN32)
  target_link_libraries(offroad PRIVATE ws2_32) # control.cpp's socket
endif()

add_executable(vehicle_test tests/vehicle_test.cpp src/proving.cpp src/roaddriver.cpp src/rut.cpp src/sim.cpp src/sky.cpp src/title.cpp src/world.cpp)
target_compile_definitions(vehicle_test PRIVATE OFFROAD_MAP_DIR="${CMAKE_SOURCE_DIR}/assets/maps/"
  OFFROAD_VEHICLE_DIR="${CMAKE_SOURCE_DIR}/vehicles/" OFFROAD_BUILD_DIR="${CMAKE_BINARY_DIR}/")
target_link_libraries(vehicle_test PRIVATE Jolt bgfx) # bgfx: sky.cpp (the title's golden hour) uses render.h's types

# Scenery checks need the models' loader and the renderer's types but never touch the GPU.
add_executable(scenery_test tests/scenery_test.cpp src/scenery.cpp src/course.cpp src/grass.cpp src/model.cpp src/render.cpp
  src/rut.cpp src/sim.cpp src/sky.cpp src/world.cpp) # sky.cpp: render.cpp's clouds (MSVC's linker wants them; Apple's got by)
target_include_directories(scenery_test PRIVATE ${CMAKE_BINARY_DIR}/include ${bgfx_SOURCE_DIR}/bgfx/examples/common
  ${bgfx_SOURCE_DIR}/bgfx/3rdparty)
target_compile_definitions(scenery_test PRIVATE OFFROAD_MAP_DIR="${CMAKE_SOURCE_DIR}/assets/maps/"
  OFFROAD_BIOME_FILE="${CMAKE_SOURCE_DIR}/assets/scenery/biome.json" OFFROAD_CLOUD_CACHE="${CMAKE_SOURCE_DIR}/.cache/clouds.bin")
target_link_libraries(scenery_test PRIVATE bgfx bimg_decode bimg bx Jolt imgui)
add_dependencies(scenery_test offroad) # the generated shader headers

add_executable(sky_test tests/sky_test.cpp src/sky.cpp)
target_link_libraries(sky_test PRIVATE bgfx) # render.h's types only

add_executable(photo_test tests/photo_test.cpp src/photo.cpp)
add_executable(marlene_test tests/marlene_test.cpp src/marlene_text.cpp)
target_compile_definitions(marlene_test PRIVATE OFFROAD_SOURCE_DIR="${CMAKE_SOURCE_DIR}/")

enable_testing()
# Writes a scratch params file into its working directory, so keep it in build/.
add_test(NAME vehicle_test COMMAND vehicle_test WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
add_test(NAME scenery_test COMMAND scenery_test WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
add_test(NAME sky_test COMMAND sky_test)
add_test(NAME photo_test COMMAND photo_test)
add_test(NAME marlene_test COMMAND marlene_test)
