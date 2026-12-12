cmake_minimum_required(VERSION 3.22)

# C is enabled for CHECK_INCLUDE_FILE below, even though everything here is C++.
project(adaptagrams VERSION 0.1 LANGUAGES C CXX)

include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR} CACHE PATH "")
# Keep the DLLs of a shared Windows build together in one directory, so that the
# test executables can be told about a single directory to find them in (see
# adaptagrams_set_test_environment() in cola/CMakeLists.txt).
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR} CACHE PATH "")

option(BUILD_SWIG_PYTHON "Enable building swig python wrapper")
option(BUILD_TESTS "Enable building tests")
option(ENABLE_CCACHE "Use ccache if available" ON)
option(BUILD_SLOW_TESTS "Enable tests that take minutes to run" OFF)

# The autotools build uses libtool, which builds shared libraries by default.
# Keep the CMake build consistent with it, except on Windows: the export macros
# in libavoid/dllexport.h are only defined for MSVC, so a MinGW DLL would be
# built without any exported symbols.
if(NOT DEFINED BUILD_SHARED_LIBS)
    set(_default_shared_libs ON)
    if(WIN32)
        set(_default_shared_libs OFF)
    endif()
    option(BUILD_SHARED_LIBS "Build shared libraries" ${_default_shared_libs})
endif()

# use ccache if available
if(ENABLE_CCACHE)
    find_program(CCACHE_PROGRAM ccache)
    if(CCACHE_PROGRAM)
        message(STATUS "Found ccache in ${CCACHE_PROGRAM}")
        set_property(GLOBAL PROPERTY RULE_LAUNCH_COMPILE "${CCACHE_PROGRAM}")
    endif()
endif()

message(STATUS "CMAKE_SYSTEM_NAME: ${CMAKE_SYSTEM_NAME}")

# optional cairo package
if(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
    set(package_name cairomm-1.16)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(package_name cairomm-svg-1.16)
else()
    set(HAVE_CAIROMM 0 CACHE BOOL "" FORCE)
endif()

if(DEFINED package_name)
    find_package(PkgConfig)
    if(PkgConfig_FOUND)
        pkg_check_modules(CAIROMM ${package_name})
        if(CAIROMM_FOUND)
            set(HAVE_CAIROMM 1 CACHE BOOL "have cairomm on system" FORCE)
            message(STATUS "CAIROMM_INCLUDE_DIRS: ${CAIROMM_INCLUDE_DIRS}")
            message(STATUS "CAIROMM_LIBRARY_DIRS: ${CAIROMM_LIBRARY_DIRS}")
            message(STATUS "CAIROMM_LIBRARIES: ${CAIROMM_LIBRARIES}")
            message(STATUS "CAIROMM_CFLAGS: ${CAIROMM_CFLAGS}")
            message(STATUS "CAIROMM_LDFLAGS: ${CAIROMM_LDFLAGS}")
        else()
            message(STATUS "${package_name} NOT FOUND")
            set(HAVE_CAIROMM 0 CACHE BOOL "" FORCE)
        endif()
    else()
        message(STATUS "PkgConfig NOT FOUND")
        set(HAVE_CAIROMM 0 CACHE BOOL "" FORCE)
    endif()
endif()

include(CheckIncludeFile)

CHECK_INCLUDE_FILE(dlfcn.h HAVE_DLFCN_H)
CHECK_INCLUDE_FILE(inttypes.h HAVE_INTTYPES_H)
CHECK_INCLUDE_FILE(stdint.h HAVE_STDINT_H)
CHECK_INCLUDE_FILE(stdio.h HAVE_STDIO_H)
CHECK_INCLUDE_FILE(stdlib.h HAVE_STDLIB_H)
CHECK_INCLUDE_FILE(strings.h HAVE_STRINGS_H)
CHECK_INCLUDE_FILE(string.h HAVE_STRING_H)
CHECK_INCLUDE_FILE(sys/stat.h HAVE_SYS_STAT_H)
CHECK_INCLUDE_FILE(sys/types.h HAVE_SYS_TYPES_H)
CHECK_INCLUDE_FILE(unistd.h HAVE_UNISTD_H)

# Config header for libcola.  Generated into the build tree: writing it into the
# source tree would break out-of-source builds, fail on a read-only source
# tree, and overwrite the header the autotools configure step generates there.
configure_file(
    ${CMAKE_SOURCE_DIR}/cola/libcola/config.h.cmake.in
    ${CMAKE_BINARY_DIR}/cola/libcola/config.h
)

if(BUILD_TESTS)
    enable_testing()
endif()


add_subdirectory(cola)


if(BUILD_SWIG_PYTHON)
    find_package(SWIG COMPONENTS python)
    find_package(Python COMPONENTS Interpreter Development.Module REQUIRED)
    if(SWIG_FOUND AND Python_FOUND)
        message(STATUS "building adaptagrams swig python extension")
        set(generated_file ${CMAKE_BINARY_DIR}/adaptagrams_wrap.cxx)
        # Generate the wrapper at build time, so that editing the interface file
        # regenerates it and a failing swig run fails the build.
        add_custom_command(
            OUTPUT ${generated_file}
            BYPRODUCTS ${CMAKE_BINARY_DIR}/adaptagrams.py
            COMMAND ${SWIG_EXECUTABLE} -DNDEBUG -c++ -python
                    -outdir ${CMAKE_BINARY_DIR}
                    -o ${generated_file} adaptagrams.i
            DEPENDS ${CMAKE_SOURCE_DIR}/cola/adaptagrams.i
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/cola
            COMMENT "Generating ${generated_file}"
            VERBATIM
        )

        python_add_library(
            _adaptagrams
            MODULE WITH_SOABI
            ${generated_file}
        )

        set_target_properties(
            _adaptagrams
            PROPERTIES
            CXX_STANDARD 11 
            CXX_STANDARD_REQUIRED ON 
            CXX_EXTENSIONS OFF
        )

        target_compile_definitions(
            _adaptagrams
            PRIVATE
            USE_ASSERT_EXCEPTIONS
            SWIG_PYTHON_SILENT_MEMLEAK
        )

        target_include_directories(
            _adaptagrams
            PUBLIC
            ${CMAKE_SOURCE_DIR}/cola
        )

        target_link_libraries(
            _adaptagrams
            PRIVATE
            avoid
            cola
            dialect
            topology
            vpsc
        )

        # The module is installed in <prefix>/<libdir>/adaptagrams and the
        # libraries it links against in <prefix>/<libdir>, so point it there.
        # Without this the extension only imports with LD_LIBRARY_PATH (or
        # DYLD_LIBRARY_PATH) set by hand.
        if(UNIX)
            if(APPLE)
                set_target_properties(_adaptagrams PROPERTIES
                    INSTALL_RPATH "@loader_path/..")
            else()
                set_target_properties(_adaptagrams PROPERTIES
                    INSTALL_RPATH "$ORIGIN/..")
            endif()
        endif()

        install(TARGETS _adaptagrams DESTINATION ${CMAKE_INSTALL_LIBDIR}/adaptagrams)
        install(FILES ${CMAKE_SOURCE_DIR}/cola/__init__.py DESTINATION ${CMAKE_INSTALL_LIBDIR}/adaptagrams)
        install(FILES ${CMAKE_BINARY_DIR}/adaptagrams.py DESTINATION ${CMAKE_INSTALL_LIBDIR}/adaptagrams)
    else()
        message(FATAL_ERROR "NotFoundError: SWIG: ${SWIG_FOUND} Python: ${Python_FOUND}")
    endif()
endif()


# "uninstall" removes what the last "cmake --install" put in place, using the
# manifest that install writes.  CMake has no such target of its own.
configure_file(
    ${CMAKE_SOURCE_DIR}/cmake_uninstall.cmake.in
    ${CMAKE_BINARY_DIR}/cmake_uninstall.cmake
    @ONLY
)

add_custom_target(uninstall
    COMMAND ${CMAKE_COMMAND} -P ${CMAKE_BINARY_DIR}/cmake_uninstall.cmake
    COMMENT "Removing the installed files"
    VERBATIM
)
