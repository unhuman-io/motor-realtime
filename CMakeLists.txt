cmake_minimum_required(VERSION 3.10)
project(motor-realtime)
include(GNUInstallDirs)
enable_testing()

set(VERSION_MAJOR "0")
set(VERSION_MINOR "18")
set(CPACK_GENERATOR "DEB")
set(CPACK_PACKAGE_CONTACT "Lee Magnusson")
set(CPACK_DEBIAN_PACKAGE_DEPENDS "libudev1")
set(CPACK_DEBIAN_PACKAGE_RECOMMENDS "usb_rt_driver")
execute_process(
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMAND bash -c "git describe --dirty --always"
    OUTPUT_VARIABLE GIT_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
execute_process(
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMAND bash -c "git rev-list ${VERSION_MAJOR}.${VERSION_MINOR}.. --count"
    OUTPUT_VARIABLE GIT_REV OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(GIT_REV)
    set(CPACK_PACKAGE_VERSION "${VERSION_MAJOR}.${VERSION_MINOR}.${GIT_REV}")
elseif(SKBUILD_PROJECT_VERSION)
    # Without the git history, in a build of the Python package from its source
    # archive: the version that the archive has (wheel/motor_realtime_version.py).
    set(CPACK_PACKAGE_VERSION "${SKBUILD_PROJECT_VERSION}")
else()
    set(CPACK_PACKAGE_VERSION "${VERSION_MAJOR}.${VERSION_MINOR}")
endif()
if(GIT_VERSION)
    set(VERSION "${CPACK_PACKAGE_VERSION}.${GIT_VERSION}")
else()
    set(VERSION "${CPACK_PACKAGE_VERSION}")
endif()
message("VERSION " ${VERSION})
set(CPACK_OUTPUT_FILE_PREFIX packages)
EXECUTE_PROCESS( COMMAND uname -m COMMAND tr -d '\n' OUTPUT_VARIABLE ARCH)
set(CPACK_PACKAGE_FILE_NAME motor-realtime-${ARCH})
configure_file(rt_version.h.in rt_version.h)
# The package's maintainer scripts run with / as the working directory, so they need the
# full path the files are installed to (CPack's DEB generator installs under /usr unless
# told otherwise).
if(NOT CPACK_PACKAGING_INSTALL_PREFIX)
    set(CPACK_PACKAGING_INSTALL_PREFIX /usr)
endif()
configure_file(postinst.in postinst @ONLY)
configure_file(postrm.in postrm @ONLY)
set(CPACK_DEBIAN_PACKAGE_CONTROL_EXTRA "${CMAKE_CURRENT_BINARY_DIR}/postinst;${CMAKE_CURRENT_BINARY_DIR}/postrm")
# Some 32 bit targets (armv6) have no instructions for a 64 bit atomic: there a
# std::atomic of a 64 bit type calls libatomic, which then is linked (ATOMIC_LIBRARY) and
# has to be on the host the package is installed to.
include(CheckCXXSourceCompiles)
check_cxx_source_compiles("
    #include <atomic>
    std::atomic<double> x;
    int main() { x = x + 1; return 0; }" ATOMIC64_WITHOUT_LIBATOMIC)
if(NOT ATOMIC64_WITHOUT_LIBATOMIC)
    set(ATOMIC_LIBRARY atomic)
    set(CPACK_DEBIAN_PACKAGE_DEPENDS "${CPACK_DEBIAN_PACKAGE_DEPENDS}, libatomic1")
endif()
INCLUDE(CPack)

include(CheckIncludeFileCXX)
check_include_file_cxx("source_location" CXX_SOURCE_LOCATION_SUPPORT)
if(CXX_SOURCE_LOCATION_SUPPORT)
    set(CMAKE_CXX_STANDARD 20)
else()
    set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE)
add_compile_options(-Werror)

option(BUILD_SHARED_LIBS "Build libraries shared" ON)
option(BUILD_PYTHON_API "build a python api module" OFF)
option(BUILD_MOTOR_UTIL "build motor util command line program" ON)
option(INSTALL_COMPLETION "install the tab completion scripts (bash, zsh, fish)" ON)
option(INSTALL_MOTOR_EMBEDDED "install motor embedded" ON)
# For Linux before 4.10 (the Jetson Nano's L4T R32 is 4.9): there a sysfs file that was read
# as empty stays at its end, so the text api goes silent after one empty reply. With this
# the library opens the file again after such a read. Not needed from 4.10 on.
option(SYSFS_REOPEN_AFTER_EMPTY_READ "work around text api replies going empty on Linux before 4.10" OFF)

# the RPATH to be used when installing, but only if it's not a system directory
list(FIND CMAKE_PLATFORM_IMPLICIT_LINK_DIRECTORIES "${CMAKE_INSTALL_PREFIX}/lib" isSystemDir)
if("${isSystemDir}" STREQUAL "-1")
    set(CMAKE_INSTALL_RPATH "$ORIGIN/../lib")
endif("${isSystemDir}" STREQUAL "-1")

if (CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Weverything \
    -Wno-c++98-compat-pedantic \
    -Wc++98-compat-extra-semi \
    -Wno-c++20-compat \
    -Wno-declaration-after-statement \
    -Wno-ctad-maybe-unsupported \
    -Wno-weak-template-vtables \
    -Wno-cast-align \
    -Wno-disabled-macro-expansion \
    -Wno-documentation-unknown-command \
    -Wno-documentation \
    -Wno-double-promotion \
    -Wno-duplicate-enum \
    -Wno-exit-time-destructors \
    -Wno-float-equal \
    -Wno-implicit-int-conversion \
    -Wno-missing-prototypes \
    -Wno-missing-variable-declarations \
    -Wno-packed \
    -Wno-padded \
    -Wno-shorten-64-to-32 \
    -Wno-sign-conversion \
    -Wno-strict-prototypes \
    -Wno-switch-enum \
    -Wno-unneeded-member-function \
    -Wno-unused-member-function \
    -Wno-undefined-reinterpret-cast \
    -Wno-implicit-float-conversion \
    -Wno-c++20-designator \
    -Wno-nested-anon-types \
    -Wno-gnu-anonymous-struct \
    -Wno-vla-extension")
endif()


add_subdirectory(3rdparty)
add_subdirectory(src)
add_subdirectory(test)

add_subdirectory(example)
install(DIRECTORY example 
    DESTINATION ${CMAKE_INSTALL_DATADIR}/${CMAKE_PROJECT_NAME})
install(DIRECTORY scripts USE_SOURCE_PERMISSIONS
    DESTINATION ${CMAKE_INSTALL_DATADIR}/${CMAKE_PROJECT_NAME})
install(DIRECTORY share/ DESTINATION ${CMAKE_INSTALL_DATADIR}/${CMAKE_PROJECT_NAME})
