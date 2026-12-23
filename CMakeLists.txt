# CMakeList.txt : CMake project for UnityAprilTags, include source and define
# project specific logic here.
#
cmake_minimum_required (VERSION 3.22)
project(UnityAprilTags VERSION 1.0.0 LANGUAGES C)

option(BUILD_SHARED_LIBS "Build shared libraries" OFF)
option(BUILD_EXAMPLES "Build example executables" OFF)
option(ASAN "Use AddressSanitizer for debug builds to detect memory issues" OFF)
option(BUILD_PYTHON_WRAPPER OFF)

include(FetchContent)
# Pinned to an apriltag master commit (2026-12-13) rather than v3.4.5: master
# has fixes this plugin needs that are not released yet (a minimum image size
# check, a divide by zero on degenerate quads, a unionfind data race, and the
# removal of a sched_yield per task that made multithreaded detection slow).
# v3.4.3+ also fixed inconsistent pixel-centre conventions that biased poses.
#
# patches/apriltag-refine-edges-image.patch adds detector->refine_edges_image so
# corner refinement can run on a linearised copy while quads are found and
# decoded on the original (see UnityAprilTags.c).
find_package(Git REQUIRED)
FetchContent_Declare(
	apriltag
	GIT_REPOSITORY https://github.com/AprilRobotics/apriltag.git
	GIT_TAG        8948f956fe271014948eeb87f7f9bbc25646fd0a
	PATCH_COMMAND  ${GIT_EXECUTABLE} checkout -- .
	       COMMAND ${GIT_EXECUTABLE} apply --whitespace=nowarn ${CMAKE_CURRENT_SOURCE_DIR}/patches/apriltag-refine-edges-image.patch
	UPDATE_DISCONNECTED TRUE
)
FetchContent_MakeAvailable(apriltag)
# apriltag turns warnings into errors for its own development; a new compiler
# warning in a vendored library should not break this build.
set_target_properties(apriltag PROPERTIES
	POSITION_INDEPENDENT_CODE ON
	COMPILE_WARNING_AS_ERROR OFF)

if (IOS)
	set(CMAKE_XCODE_ATTRIBUTE_CODE_SIGNING_REQUIRED "NO")
	set(LIBRARY_TARGET_TYPE STATIC)
else()
	set(LIBRARY_TARGET_TYPE SHARED)
endif()

if (CMAKE_C_COMPILER_ID MATCHES "Clang")
	target_compile_options(apriltag PRIVATE -Wno-shorten-64-to-32)
endif()

# Add source to this project's executable.
add_library (UnityAprilTags ${LIBRARY_TARGET_TYPE} "UnityAprilTags.c" "tag_pose.c")
# Xcode's Release default is -Os (other generators use -O3). Detection is
# compute bound, so optimise for speed on macOS and iOS too.
if (CMAKE_GENERATOR STREQUAL "Xcode")
	set_target_properties(UnityAprilTags apriltag PROPERTIES
		XCODE_ATTRIBUTE_GCC_OPTIMIZATION_LEVEL[variant=Release] "3")
endif()
set_target_properties(UnityAprilTags PROPERTIES
	PUBLIC_HEADER "UnityAprilTags.h"
	C_STANDARD 11
	C_STANDARD_REQUIRED ON)

# Embed the apriltag library directly into this one
# This is done instead of linking so that static versions of the UnityAprilTags library are standalone
target_sources(UnityAprilTags PRIVATE $<TARGET_OBJECTS:apriltag>)
target_include_directories(UnityAprilTags PRIVATE $<TARGET_PROPERTY:apriltag,INTERFACE_INCLUDE_DIRECTORIES>)
# apriltag needs pthreads and libm on Unix. Link them here so the shared library
# has no unresolved symbols (the embedded objects don't carry apriltag's own
# link dependencies).
if (NOT WIN32)
	find_package(Threads REQUIRED)
	target_link_libraries(UnityAprilTags PRIVATE Threads::Threads m)
endif()

if (CMAKE_C_COMPILER_ID MATCHES "Clang|GNU")
	target_compile_options(UnityAprilTags PRIVATE -Wall -Wextra)
endif()

# Desktop smoke test: renders a tag, runs the plugin API on it and checks the
# decoded id and pose. Run with `ctest --test-dir out/build/<preset> -C Release`.
option(UNITY_APRILTAGS_BUILD_TESTS "Build the UnityAprilTags smoke test" ON)
if (UNITY_APRILTAGS_BUILD_TESTS AND NOT IOS)
	enable_testing()
	add_subdirectory(tests)
endif()

install(TARGETS UnityAprilTags
	EXPORT UnityAprilTagsTargets
)

install(EXPORT UnityAprilTagsTargets
	FILE UnityAprilTagsTargets.cmake
	NAMESPACE UnityAprilTags::
	DESTINATION lib/cmake/UnityAprilTags
)