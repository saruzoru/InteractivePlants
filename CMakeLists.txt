cmake_minimum_required(VERSION 3.25)
project(InteractiveFoliage VERSION 1.7.2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

# One DLL for SE 1.5.97, AE 1.6.318-1.6.1179 (Steam/GOG) and 1.7.x through Address Library, and Skyrim VR 1.4.15
# through VR Address Library. VR is built in but has never been run.
set(IFOL_COMMONLIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/extern/CommonLibSSE-NG" CACHE PATH "CommonLibSSE-NG checkout")

if(MSVC)
  file(TO_NATIVE_PATH "${IFOL_COMMONLIB_DIR}" IFOL_CLIB_NATIVE)
  file(TO_NATIVE_PATH "${CMAKE_CURRENT_SOURCE_DIR}" IFOL_SRC_NATIVE)
  add_compile_options(
    "/d1trimfile:${IFOL_CLIB_NATIVE}\\"
    "/d1trimfile:${IFOL_COMMONLIB_DIR}/"
    "/d1trimfile:${IFOL_SRC_NATIVE}\\"
    "/d1trimfile:${CMAKE_CURRENT_SOURCE_DIR}/"
  )
endif()

set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(ENABLE_SKYRIM_SE ON CACHE BOOL "" FORCE)
set(ENABLE_SKYRIM_AE ON CACHE BOOL "" FORCE)
set(ENABLE_SKYRIM_VR ON CACHE BOOL "" FORCE)
set(COMMONLIB_ENABLE_IPO OFF CACHE BOOL "" FORCE)
set(SKSE_SUPPORT_PATCH_SAFETY OFF CACHE BOOL "" FORCE)
add_subdirectory("${IFOL_COMMONLIB_DIR}" CommonLib EXCLUDE_FROM_ALL)

add_library(InteractiveFoliage SHARED
  src/Settings.cpp
  src/Alpha.cpp
  src/Analysis.cpp
  src/Pieces.cpp
  src/Foliage.cpp
  src/Grass.cpp
  src/Menu.cpp
  src/Projectiles.cpp
  src/main.cpp
)
target_link_libraries(InteractiveFoliage PRIVATE CommonLibSSE::CommonLibSSE Shell32 Ole32)
target_include_directories(InteractiveFoliage PRIVATE src)
target_precompile_headers(InteractiveFoliage PRIVATE src/PCH.h)
target_compile_definitions(InteractiveFoliage PRIVATE
  NOMINMAX WIN32_LEAN_AND_MEAN UNICODE _UNICODE _SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING)
if(MSVC)
  target_compile_options(InteractiveFoliage PRIVATE /W4 /permissive- /Zc:preprocessor /EHsc /MP)
  target_link_options(InteractiveFoliage PRIVATE "/PDBALTPATH:InteractiveFoliage.pdb")
endif()
