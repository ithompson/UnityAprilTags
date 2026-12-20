add_executable(UnityAprilTagsSmokeTest smoke_test.c)
target_include_directories(UnityAprilTagsSmokeTest PRIVATE
	${PROJECT_SOURCE_DIR}
	$<TARGET_PROPERTY:apriltag,INTERFACE_INCLUDE_DIRECTORIES>)
set_target_properties(UnityAprilTagsSmokeTest PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
# The plugin only exports its own API, so the test links apriltag directly for
# the tag renderer.
target_link_libraries(UnityAprilTagsSmokeTest PRIVATE UnityAprilTags apriltag)
add_test(NAME UnityAprilTagsSmokeTest COMMAND UnityAprilTagsSmokeTest)

# Perspective renders of several tags: checks corner and pose accuracy and
# conventions. Run the executable with `--bench 20` for timings.
add_executable(UnityAprilTagsPoseTest pose_test.c)
target_include_directories(UnityAprilTagsPoseTest PRIVATE
	${PROJECT_SOURCE_DIR}
	$<TARGET_PROPERTY:apriltag,INTERFACE_INCLUDE_DIRECTORIES>)
set_target_properties(UnityAprilTagsPoseTest PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
target_link_libraries(UnityAprilTagsPoseTest PRIVATE UnityAprilTags apriltag)
if (NOT WIN32)
	target_link_libraries(UnityAprilTagsPoseTest PRIVATE m)
endif()
add_test(NAME UnityAprilTagsPoseTest COMMAND UnityAprilTagsPoseTest)

if (WIN32)
	# Make the freshly built DLL findable at test time.
	set_tests_properties(UnityAprilTagsSmokeTest UnityAprilTagsPoseTest PROPERTIES
		ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:UnityAprilTags>")
endif()
