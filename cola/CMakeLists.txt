cmake_minimum_required(VERSION 3.22)

# The version is set in one place and read by the autotools configure script as
# well (see configure.ac).
project(adaptagrams VERSION 3.0.0)

include(GNUInstallDirs)

# Default to C++11, but let the command line override it: cairomm 1.16 and
# later need C++14/17, and -DCMAKE_CXX_STANDARD=17 is how the optional CairoMM
# code is enabled (see the cairomm section below).
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 11)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Keep libraries, DLLs and test executables together in the build root, so
# that tests can be told about a single directory to find the shared libraries
# in (see adaptagrams_set_test_environment() below).
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR} CACHE PATH "")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR} CACHE PATH "")

option(BUILD_TESTING "Build the test suite" OFF)
option(BUILD_SLOW_TESTS "Enable tests that take minutes to run" OFF)
option(BUILD_SWIG_PYTHON "Enable building the SWIG Python wrapper" OFF)
option(ENABLE_CCACHE "Use ccache if available" ON)
option(ADAPTAGRAMS_WERROR "Treat compiler warnings in Adaptagrams code as errors" ON)

# Build everything, tests and GoogleTest included, with AddressSanitizer
# (LeakSanitizer included) and UndefinedBehaviorSanitizer. Some tests rely on
# it: they check for use after free or leaks and pass without it. GCC and
# Clang only.
option(ADAPTAGRAMS_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
if(ADAPTAGRAMS_SANITIZE)
    if(MSVC)
        message(FATAL_ERROR "ADAPTAGRAMS_SANITIZE is supported with GCC and Clang only")
    endif()
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
endif()

# Run clang-tidy while compiling (optional; requires clang-tidy on PATH).
# Diagnostics go to the build log and don't fail the build.  CI runs this as
# a non-blocking job; ADAPTAGRAMS_CLANG_TIDY_CHECKS selects the checks
# (Aksem #139).
option(ADAPTAGRAMS_CLANG_TIDY "Run clang-tidy on C++ sources during the build" OFF)
if(ADAPTAGRAMS_CLANG_TIDY)
    find_program(CLANG_TIDY_EXE NAMES clang-tidy
            clang-tidy-23 clang-tidy-22 clang-tidy-21 clang-tidy-20
            clang-tidy-19 clang-tidy-18 clang-tidy-17 clang-tidy-16)
    if(NOT CLANG_TIDY_EXE)
        message(FATAL_ERROR "ADAPTAGRAMS_CLANG_TIDY is ON but clang-tidy was not found")
    endif()
    set(ADAPTAGRAMS_CLANG_TIDY_CHECKS
            "-*,bugprone-*,performance-*,misc-unused-using-decls,clang-analyzer-*"
            CACHE STRING "Checks passed to clang-tidy --checks")
    set(CMAKE_CXX_CLANG_TIDY
            "${CLANG_TIDY_EXE};--quiet;--checks=${ADAPTAGRAMS_CLANG_TIDY_CHECKS}")
    message(STATUS "Using clang-tidy: ${CLANG_TIDY_EXE}")
endif()

# Build the libavoid benchmarks in libavoid/benchmarks/, with Google Benchmark
# (fetched at configure time). Their numbers mean something only in an
# optimised build without sanitizers: with this option on and no build type
# given, the build type defaults to Release.
option(ADAPTAGRAMS_BENCHMARKS "Build the libavoid benchmarks" OFF)
if(ADAPTAGRAMS_BENCHMARKS AND NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    message(STATUS "ADAPTAGRAMS_BENCHMARKS is on and no build type is given: building in Release")
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(AVOID_PROFILE "Time libavoid's routing phases" OFF)
if(AVOID_PROFILE)
    add_compile_definitions(AVOID_PROFILE)
endif()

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

# Optional CairoMM, used by libcola's SVG output. Distributions name the
# pkg-config module differently (Debian/Ubuntu and MSYS2 provide
# cairomm-svg-1.16, Homebrew on macOS only cairomm-1.16, older systems only
# cairomm-1.0) and nothing about the search is platform specific, so try the
# candidates in order and use the first one that is found. The svg variant
# comes first because it guarantees the SVG surface support that
# libcola/output_svg.cpp needs.
set(cairomm_modules
    cairomm-svg-1.16
    cairomm-1.16
    cairomm-1.14
    cairomm-1.0
)

find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    foreach(module ${cairomm_modules})
        if(NOT HAVE_CAIROMM)
            pkg_check_modules(CAIROMM QUIET ${module})
            if(CAIROMM_FOUND)
                set(HAVE_CAIROMM 1 CACHE BOOL "have cairomm on system" FORCE)
                set(CAIROMM_MODULE ${module}
                    CACHE STRING "cairomm pkg-config module in use" FORCE)
                message(STATUS "Found ${module} ${CAIROMM_VERSION}")
            endif()
        endif()
    endforeach()
else()
    message(STATUS "PkgConfig NOT FOUND, so cairomm will not be used")
endif()

if(NOT HAVE_CAIROMM)
    set(HAVE_CAIROMM 0 CACHE BOOL "" FORCE)
endif()

# Detecting cairomm is not enough: cairomm 1.16 and later are built on
# sigc++-3.0, whose headers need C++14 or C++17, while this project compiles
# with C++11. Compile the header with the flags in use and keep the CairoMM
# code off when that fails, so that a system with a modern cairomm still
# builds; configure with -DCMAKE_CXX_STANDARD=17 to enable it.
if(HAVE_CAIROMM)
    include(CheckCXXSourceCompiles)
    set(CMAKE_REQUIRED_INCLUDES ${CAIROMM_INCLUDE_DIRS})
    check_cxx_source_compiles(
        "#include <cairomm/context.h>\nint main() { return 0; }"
        HAVE_CAIROMM_HEADERS_COMPILE
    )
    unset(CMAKE_REQUIRED_INCLUDES)
    if(NOT HAVE_CAIROMM_HEADERS_COMPILE)
        message(WARNING
            "cairomm was found but its headers do not compile with "
            "CMAKE_CXX_STANDARD=${CMAKE_CXX_STANDARD} (cairomm 1.16 and later "
            "need C++14/17); CairoMM support disabled, configure with "
            "-DCMAKE_CXX_STANDARD=17 to enable it")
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

# Config header for libcola. Generated into the build tree: writing it into the
# source tree would break out-of-source builds, fail on a read-only source
# tree, and overwrite the header the autotools configure step generates there.
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/libcola)
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/libcola/config.h.cmake.in
    ${CMAKE_BINARY_DIR}/libcola/config.h
)

if(BUILD_TESTING)
    enable_testing()
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    find_package(GTest QUIET)
    if(GTest_FOUND)
        message(STATUS "Using system GoogleTest")
    else()
        message(STATUS "Fetching GoogleTest")
        FetchContent_Declare(
            googletest
            URL https://github.com/google/googletest/archive/af29db7ec28d6df1c7f0f745186884091e602e07.zip
        )
        # GoogleTest and GoogleMock must not add their own install rules to
        # the adaptagrams installation.
        set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
        # For Windows: Prevent overriding the parent project's compiler/linker settings
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(googletest)
    endif()
    include(GoogleTest)
    set(PROJECT_DIR ${CMAKE_SOURCE_DIR})
    include(cmake/Testing.cmake)
endif()

# Common compile definitions for all libraries and tests.
set(COMMON_COMPILE_DEFINITIONS
    # libavoid
    # No NDEBUG here: CMake already defines it for the Release configurations,
    # and defining it unconditionally would disable COLA_ASSERT in Debug builds
    # too, silently disabling the invariant checks the regression tests rely on.
    #
    # Nor LIBAVOID_EXPORTS: it decides whether AVOID_EXPORT expands to
    # dllexport or dllimport, so it must be set on the libavoid target alone
    # (see libavoid/CMakeLists.txt) and never be inherited by consumers.
    $<$<PLATFORM_ID:Windows>:NOMINMAX>
    $<$<PLATFORM_ID:Windows>:WIN32>
    $<$<PLATFORM_ID:Windows>:_WINDOWS>
    # fopen(), getenv() and sprintf() are used in portable code paths; MSVC's
    # deprecation of them (C4996) is about its non-portable _s variants.
    $<$<CXX_COMPILER_ID:MSVC>:_CRT_SECURE_NO_WARNINGS>
)

# Warning flags applied to Adaptagrams' own libraries, tests and tools.  They
# are not added globally (add_compile_options) so that fetched third-party code
# such as GoogleTest, and the SWIG-generated Python wrapper, are built without
# them.  ADAPTAGRAMS_WERROR turns warnings into errors by default.
set(ADAPTAGRAMS_WARNING_OPTIONS
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wextra>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wpedantic>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wpointer-arith>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wcast-align>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wsign-compare>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Woverloaded-virtual>
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wswitch>
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<CXX_COMPILER_ID:MSVC>:/permissive->
)
if(ADAPTAGRAMS_WERROR)
    list(APPEND ADAPTAGRAMS_WARNING_OPTIONS
        $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Werror>
        $<$<CXX_COMPILER_ID:MSVC>:/WX>
    )
endif()

# Applies the warning options to one Adaptagrams target.
function(adaptagrams_target_warnings TARGET)
    target_compile_options(${TARGET} PRIVATE ${ADAPTAGRAMS_WARNING_OPTIONS})
endfunction()

# Installs a library target and its public headers, and generates the matching
# pkg-config file, mirroring what the automake build does with libtool and
# pkgconfig_DATA.
#
# adaptagrams_add_library_target(<name> <header subdir> <headers...>)
function(adaptagrams_add_library_target LIB_NAME HEADER_DIR)

    install(
        TARGETS ${LIB_NAME}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    )

    install(
        FILES ${ARGN}
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/${HEADER_DIR}
    )

    # pkg-config file, if the library ships one (libproject does not, matching
    # the automake build).
    set(_pc_template ${CMAKE_CURRENT_SOURCE_DIR}/lib${LIB_NAME}.pc.in)
    if(EXISTS ${_pc_template})
        set(VERSION ${PROJECT_VERSION})
        # Relocatable, so that the file stays correct when the installation is
        # relocated with "cmake --install --prefix" or packaged with DESTDIR.
        set(prefix "\${pcfiledir}/../..")
        set(exec_prefix "\${prefix}")
        set(libdir "\${exec_prefix}/${CMAKE_INSTALL_LIBDIR}")
        set(includedir "\${prefix}/${CMAKE_INSTALL_INCLUDEDIR}")
        # @ONLY, so that the ${libdir} / ${includedir} references in the
        # template are left for pkg-config to expand rather than expanded here.
        configure_file(
            ${_pc_template}
            ${CMAKE_CURRENT_BINARY_DIR}/lib${LIB_NAME}.pc
            @ONLY
        )
        install(
            FILES ${CMAKE_CURRENT_BINARY_DIR}/lib${LIB_NAME}.pc
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig
        )
    endif()
endfunction()

# Test executables have to be able to load the library DLLs at run time. CMake
# sets an rpath for the build tree on Unix, but there is no equivalent on
# Windows, so put the directory holding the shared libraries on PATH instead.
function(adaptagrams_set_test_environment TEST_NAME)
    set_tests_properties(${TEST_NAME} PROPERTIES
        ENVIRONMENT_MODIFICATION
        "PATH=path_list_prepend:${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
endfunction()

add_subdirectory(libavoid)
add_subdirectory(libvpsc)
add_subdirectory(libcola)
add_subdirectory(libtopology)
add_subdirectory(libdialect)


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
            DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/adaptagrams.i
            WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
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
            ${CMAKE_CURRENT_SOURCE_DIR}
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

        if(MINGW)
            # Make the Python extension independent of the MinGW runtime DLLs:
            # Python's extension loader does not search PATH for dependencies.
            target_link_options(_adaptagrams PRIVATE -static-libgcc -static-libstdc++)
        endif()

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
        install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/__init__.py DESTINATION ${CMAKE_INSTALL_LIBDIR}/adaptagrams)
        install(FILES ${CMAKE_BINARY_DIR}/adaptagrams.py DESTINATION ${CMAKE_INSTALL_LIBDIR}/adaptagrams)
    else()
        message(FATAL_ERROR "NotFoundError: SWIG: ${SWIG_FOUND} Python: ${Python_FOUND}")
    endif()
endif()


# "uninstall" removes what the last "cmake --install" put in place, using the
# manifest that install writes. CMake has no such target of its own.
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/../cmake_uninstall.cmake.in
    ${CMAKE_BINARY_DIR}/cmake_uninstall.cmake
    @ONLY
)

add_custom_target(uninstall
    COMMAND ${CMAKE_COMMAND} -P ${CMAKE_BINARY_DIR}/cmake_uninstall.cmake
    COMMENT "Removing the installed files"
    VERBATIM
)
