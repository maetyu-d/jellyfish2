cmake_minimum_required(VERSION 3.20)
project(Pelagic LANGUAGES CXX OBJCXX)

add_library(pelagic_world STATIC src/World.cpp src/Drawing.cpp src/Game.cpp src/Jellyfish.cpp src/Medusa.cpp src/Signals.cpp src/Nerves.cpp)
target_compile_features(pelagic_world PUBLIC cxx_std_17)
target_include_directories(pelagic_world PUBLIC src)
target_link_libraries(pelagic_world PUBLIC "-framework CoreGraphics" "-framework CoreFoundation")

include(CTest)
if(BUILD_TESTING)
    add_executable(pelagic_reflexes tests/Reflexes.cpp)
    target_link_libraries(pelagic_reflexes PRIVATE pelagic_world)
    add_test(NAME colony_reflexes COMMAND pelagic_reflexes)
    add_executable(pelagic_forms tests/Forms.cpp)
    target_link_libraries(pelagic_forms PRIVATE pelagic_world)
    add_test(NAME amorphous_forms COMMAND pelagic_forms)
endif()

add_executable(pelagic_bake_meshes tools/BakeMeshes.cpp)
target_link_libraries(pelagic_bake_meshes PRIVATE pelagic_world)
set(mesh_archive "${CMAKE_CURRENT_BINARY_DIR}/Medusae.mesh")
add_custom_command(OUTPUT "${mesh_archive}"
    COMMAND pelagic_bake_meshes "${mesh_archive}.tmp"
    COMMAND "${CMAKE_COMMAND}" -E rename "${mesh_archive}.tmp" "${mesh_archive}"
    DEPENDS pelagic_bake_meshes
    VERBATIM)

set_source_files_properties("${mesh_archive}" src/JellyOptics.h src/Ocean.metal PROPERTIES MACOSX_PACKAGE_LOCATION Resources)
add_executable(Pelagic MACOSX_BUNDLE src/Mac.mm src/MetalPainter.mm src/Ocean.metal src/JellyOptics.h "${mesh_archive}")
set_target_properties(Pelagic PROPERTIES
    OBJCXX_STANDARD 17
    OBJCXX_STANDARD_REQUIRED YES
    MACOSX_BUNDLE_GUI_IDENTIFIER "local.pelagic.slowdrift"
    MACOSX_BUNDLE_BUNDLE_NAME "Pelagic")
target_compile_options(Pelagic PRIVATE -fobjc-arc)
target_link_libraries(Pelagic PRIVATE pelagic_world "-framework AppKit" "-framework QuartzCore" "-framework Metal")

add_executable(pelagic_bake_shaders tools/BakeShaders.mm)
target_include_directories(pelagic_bake_shaders PRIVATE src)
target_compile_options(pelagic_bake_shaders PRIVATE -fobjc-arc)
target_link_libraries(pelagic_bake_shaders PRIVATE "-framework Foundation" "-framework Metal")
set(shader_resources "${CMAKE_CURRENT_BINARY_DIR}/ocean-shaders")
set(shader_stamp "${CMAKE_CURRENT_BINARY_DIR}/ocean-shaders.stamp")
add_custom_command(OUTPUT "${shader_stamp}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${shader_resources}"
    COMMAND pelagic_bake_shaders "${CMAKE_CURRENT_SOURCE_DIR}/src" "${shader_resources}/Ocean.metallib"
    COMMAND "${CMAKE_COMMAND}" -E touch "${shader_stamp}"
    DEPENDS pelagic_bake_shaders src/Ocean.metal src/JellyOptics.h
    VERBATIM)
add_custom_target(pelagic_shaders DEPENDS "${shader_stamp}")
add_dependencies(Pelagic pelagic_shaders)
set_property(TARGET Pelagic APPEND PROPERTY LINK_DEPENDS "${shader_stamp}")

add_custom_command(TARGET Pelagic POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E rm -f "$<TARGET_BUNDLE_CONTENT_DIR:Pelagic>/Resources/Ocean.metallib"
    COMMAND "${CMAKE_COMMAND}" -E copy_directory "${shader_resources}" "$<TARGET_BUNDLE_CONTENT_DIR:Pelagic>/Resources"
    COMMAND /usr/bin/codesign --force --sign - "$<TARGET_BUNDLE_DIR:Pelagic>"
    VERBATIM)

# Opt-in offscreen timing uses the same baked assets as the signed app.
add_executable(pelagic_timing MACOSX_BUNDLE EXCLUDE_FROM_ALL tools/FrameTiming.mm src/MetalPainter.mm)
add_dependencies(pelagic_timing Pelagic)
set_target_properties(pelagic_timing PROPERTIES OBJCXX_STANDARD 17 OBJCXX_STANDARD_REQUIRED YES)
target_compile_options(pelagic_timing PRIVATE -fobjc-arc)
target_link_libraries(pelagic_timing PRIVATE pelagic_world "-framework AppKit" "-framework QuartzCore" "-framework Metal")
set_property(TARGET pelagic_timing APPEND PROPERTY LINK_DEPENDS "${shader_stamp}" "${mesh_archive}")
add_custom_command(TARGET pelagic_timing POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_directory "$<TARGET_BUNDLE_CONTENT_DIR:Pelagic>/Resources"
            "$<TARGET_BUNDLE_CONTENT_DIR:pelagic_timing>/Resources"
    VERBATIM)
