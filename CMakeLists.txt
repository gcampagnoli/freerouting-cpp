cmake_minimum_required(VERSION 3.20)
project(freerouting_cpp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(GNUInstallDirs)

option(FREEROUTING_BUILD_CLI "Build the command line router" ON)
option(FREEROUTING_BUILD_GUI "Build the gtkmm 4 GUI" OFF)
option(FREEROUTING_BUILD_TESTS "Build the unit tests" ON)
option(FREEROUTING_USE_MIMALLOC "Allocate with mimalloc (faster for the many small geometry objects)" OFF)

# Boost: multiprecision (BigInteger replacement) and geometry are header-only.
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)  # use Boost's own BoostConfig.cmake
endif()
find_package(Boost 1.80 REQUIRED)
find_package(Threads REQUIRED)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # -fwrapv: Java int/long arithmetic wraps on overflow; keep that semantic.
  add_compile_options(-Wall -Wextra -Wno-unused-parameter -fwrapv)
endif()

file(GLOB_RECURSE FREEROUTING_CORE_SOURCES CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/src/freerouting/*.cpp)

add_library(freerouting_core STATIC ${FREEROUTING_CORE_SOURCES})
target_include_directories(freerouting_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(freerouting_core PUBLIC Boost::headers Threads::Threads)
set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/src/freerouting/mcp/McpServer.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/freerouting/mcp/DebugViewServer.cpp
  PROPERTIES COMPILE_DEFINITIONS FREEROUTING_CPP_VERSION="${PROJECT_VERSION}")

# mimalloc: the router allocates huge numbers of small, short-lived objects (shared_ptr geometry),
# which the JVM allocates almost for free. Each executable compiles apps/mimalloc_override.cpp,
# which replaces operator new/delete with mimalloc (all platforms); on Linux the shared library
# also replaces malloc/free. The override file references mimalloc, so linkers with --as-needed
# keep the library.
if(FREEROUTING_USE_MIMALLOC)
  # No version in find_package: mimalloc's version file accepts only its own major version.
  find_package(mimalloc REQUIRED)
  if(mimalloc_VERSION VERSION_LESS 2.0)
    message(FATAL_ERROR "mimalloc >= 2.0 required, found ${mimalloc_VERSION}")
  endif()
  if(MINGW AND TARGET mimalloc-static)
    # Static on Windows: the executables must start without MSYS2 on the PATH (MCP clients).
    set(FREEROUTING_MIMALLOC_TARGET mimalloc-static)
  elseif(TARGET mimalloc)
    set(FREEROUTING_MIMALLOC_TARGET mimalloc)
  else()
    set(FREEROUTING_MIMALLOC_TARGET mimalloc-static)
  endif()
  message(STATUS "Allocator: mimalloc ${mimalloc_VERSION} (${FREEROUTING_MIMALLOC_TARGET})")
endif()

function(freerouting_use_allocator target)
  if(MINGW)
    # Self-contained Windows executables: no libstdc++, libgcc, libwinpthread or mimalloc DLLs to
    # find at start-up (an MCP client launches the server without MSYS2 on the PATH; a missing
    # DLL ends the process with 0xC0000135 before main).
    target_link_options(${target} PRIVATE -static)
  endif()
  if(FREEROUTING_USE_MIMALLOC)
    target_sources(${target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/apps/mimalloc_override.cpp)
    target_link_libraries(${target} PRIVATE ${FREEROUTING_MIMALLOC_TARGET})
    target_compile_definitions(${target} PRIVATE FREEROUTING_MIMALLOC)
    if(MINGW)
      # Windows DLLs do not see the operator new/delete of the executable: the shared
      # libstdc++-6.dll would allocate with the C runtime heap memory that the executable then
      # frees with mimalloc (heap corruption). Link libstdc++ into the executable instead.
      target_link_options(${target} PRIVATE -static-libstdc++ -static-libgcc)
    endif()
  endif()
endfunction()

if(FREEROUTING_BUILD_CLI)
  add_executable(freerouting_cli ${CMAKE_CURRENT_SOURCE_DIR}/apps/freerouting_cli.cpp)
  target_link_libraries(freerouting_cli PRIVATE freerouting_core)
  freerouting_use_allocator(freerouting_cli)
  install(TARGETS freerouting_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

  # Model Context Protocol server (stdio), see src/freerouting/mcp/McpServer.hpp.
  add_executable(freerouting_mcp ${CMAKE_CURRENT_SOURCE_DIR}/apps/freerouting_mcp.cpp)
  target_link_libraries(freerouting_mcp PRIVATE freerouting_core)
  freerouting_use_allocator(freerouting_mcp)
  install(TARGETS freerouting_mcp RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(FREEROUTING_BUILD_GUI)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GTKMM REQUIRED IMPORTED_TARGET gtkmm-4.0>=4.10)
  add_executable(freerouting_gui ${CMAKE_CURRENT_SOURCE_DIR}/apps/freerouting_gui.cpp)
  target_link_libraries(freerouting_gui PRIVATE freerouting_core PkgConfig::GTKMM)
  freerouting_use_allocator(freerouting_gui)
  if(WIN32)
    set_target_properties(freerouting_gui PROPERTIES WIN32_EXECUTABLE ON)
  endif()
  install(TARGETS freerouting_gui RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  if(UNIX AND NOT APPLE)
    install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/packaging/freerouting-cpp.desktop
      DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
  endif()
endif()

if(FREEROUTING_BUILD_TESTS)
  enable_testing()
  file(GLOB FREEROUTING_TEST_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp)
  add_executable(freerouting_tests ${FREEROUTING_TEST_SOURCES})
  target_link_libraries(freerouting_tests PRIVATE freerouting_core)
  freerouting_use_allocator(freerouting_tests)
  # Directory with fixtures/ and examples/ laid out as in the Java Freerouting repository.
  # tests/data holds the designs the tests use; point it to a Freerouting checkout to run the
  # opt-in FREEROUTING_ALL_FIXTURES test over every fixture.
  set(FREEROUTING_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/tests/data" CACHE PATH
    "Directory with the test designs (fixtures/, examples/)")
  target_compile_definitions(freerouting_tests PRIVATE
    FREEROUTING_REPO_ROOT="${FREEROUTING_REPO_ROOT}")
  add_test(NAME freerouting_tests COMMAND freerouting_tests)
endif()

install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/PORTING.md
  DESTINATION ${CMAKE_INSTALL_DOCDIR})
