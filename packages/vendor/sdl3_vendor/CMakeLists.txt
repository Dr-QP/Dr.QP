cmake_minimum_required(VERSION 3.30..3.31)
project(sdl3_vendor)

option(FORCE_BUILD_VENDOR_PKG
  "Build SDL3 from source, even if a system-installed package is available"
  OFF)

find_package(ament_cmake REQUIRED)

if(NOT FORCE_BUILD_VENDOR_PKG)
  list(INSERT CMAKE_MODULE_PATH 0 "${CMAKE_CURRENT_SOURCE_DIR}/cmake/Modules")
  find_package(SDL3_CUSTOM QUIET)
endif()

if(NOT SDL3_FOUND)
  include(ExternalProject)

  externalproject_add(SDL3-3.4.4
    PREFIX SDL3-3.4.4
    # The default build directory, <source>-build, has the source directory as a
    # string prefix. SDL's sdl_source_group() matches by string prefix and then
    # hands generated headers from the build tree to source_group(TREE <source>),
    # which CMake >= 4.5 rejects.
    BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}/SDL3-3.4.4/build"
    GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
    GIT_TAG 5848e584a1b606de26e3dbd1c7e4ecbc34f807a6 # release-3.4.4
    UPDATE_DISCONNECTED TRUE
    CMAKE_ARGS
      -DBUILD_SHARED_LIBS=ON
      -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
      -DCMAKE_INSTALL_PREFIX=${CMAKE_CURRENT_BINARY_DIR}/SDL3
      -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}
      -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
      # SDL puts -D_GNU_SOURCE=1 in CMAKE_REQUIRED_FLAGS so its configure
      # checks see glibc's __USE_GNU declarations, but CMake >= 4.4 dropped
      # CMAKE_REQUIRED_FLAGS from check_symbol_exists(). Without it,
      # HAVE_GETRESUID/HAVE_GETRESGID come out false and SDL_gtk.c redeclares
      # getresuid()/getresgid() static, which clashes with <unistd.h>.
      # Passing the define through CMAKE_<LANG>_FLAGS reaches try_compile()
      # regardless of the CMake version.
      "-DCMAKE_C_FLAGS=${CMAKE_C_FLAGS} -D_GNU_SOURCE=1"
      "-DCMAKE_CXX_FLAGS=${CMAKE_CXX_FLAGS} -D_GNU_SOURCE=1"
      -DSDL_UNIX_CONSOLE_BUILD=ON
      -DSDL_AUDIO=OFF
      -DSDL_CAMERA=OFF
      -DSDL_EXAMPLES=OFF
      -DSDL_GPU=OFF
      -DSDL_RENDER=OFF
      -DSDL_TEST_LIBRARY=OFF
      -DSDL_TESTS=OFF
      -DSDL_VIDEO=OFF
    INSTALL_DIR "${CMAKE_CURRENT_BINARY_DIR}/SDL3"
  )

  install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/SDL3/
    DESTINATION ${CMAKE_INSTALL_PREFIX})
endif()

install(DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package(
  CONFIG_EXTRAS "sdl3_vendor-extras.cmake"
)
