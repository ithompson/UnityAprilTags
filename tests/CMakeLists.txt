add_executable(UnityAprilTagsSmokeTest smoke_test.c)
target_include_directories(UnityAprilTagsSmokeTest PRIVATE
	${PROJECT_SOURCE_DIR}
	$<TARGET_PROPERTY:apriltag,INTERFACE_INCLUDE_DIRECTORIES>)
set_target_properties(UnityAprilTagsSmokeTest PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
# The plugin only exports its own API, so the test links apriltag directly for
# the tag renderer.
target_link_libraries(UnityAprilTagsSmokeTest PRIVATE UnityAprilTags apriltag)
add_test(NAME UnityAprilTagsSmokeTest COMMAND UnityAprilTagsSmokeTest)
if (WIN32)
	# Make the freshly built DLL findable at test time.
	set_tests_properties(UnityAprilTagsSmokeTest PROPERTIES
		ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:UnityAprilTags>")
endif()
