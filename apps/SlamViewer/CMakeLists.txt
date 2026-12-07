include(FetchContent)

if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()
enable_language(C)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
set(GLAD_PROFILE core CACHE STRING "" FORCE)
set(GLAD_API gl=4.3 CACHE STRING "" FORCE)
set(GLAD_REPRODUCIBLE ON CACHE BOOL "" FORCE)
set(GLAD_NO_LOADER ON CACHE BOOL "" FORCE)

FetchContent_Declare(glfw
    URL https://codeload.github.com/glfw/glfw/tar.gz/refs/tags/3.4
    URL_HASH SHA256=c038d34200234d071fae9345bc455e4a8f2f544ab60150765d7704e08f3dac01)
FetchContent_Declare(glad
    URL https://codeload.github.com/Dav1dde/glad/tar.gz/refs/tags/v0.1.36
    URL_HASH SHA256=8470ed1b0e9fbe88e10c34770505c8a1dc8ccb78cadcf673331aaf5224f963d2)
FetchContent_Declare(imgui
    URL https://codeload.github.com/ocornut/imgui/tar.gz/refs/tags/v1.91.9b
    URL_HASH SHA256=8e1bbc76c71d74fef2fb85db7e7ca8eba13d6a86623c54992b60162db554ffdb)
FetchContent_MakeAvailable(glfw imgui)
# GLAD 0.1 still declares a pre-3.5 minimum; keep the compatibility
# override inside this optional app so it does not affect Slam.
function(fetch_viewer_glad)
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.0 AND CMAKE_POLICY_VERSION_MINIMUM VERSION_LESS 3.10)
        set(CMAKE_POLICY_VERSION_MINIMUM 3.10)
    endif()
    FetchContent_MakeAvailable(glad)
endfunction()
fetch_viewer_glad()

add_library(SlamViewerImGui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
target_include_directories(SlamViewerImGui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
target_link_libraries(SlamViewerImGui PRIVATE glfw)

add_executable(SlamViewer main.cpp ReplaySession.cpp PointCloudSceneRenderer.cpp)
target_compile_features(SlamViewer PRIVATE cxx_std_17)
target_compile_definitions(SlamViewer PRIVATE NOMINMAX GLFW_INCLUDE_NONE _USE_MATH_DEFINES)
target_include_directories(SlamViewer PRIVATE
    "${PROJECT_SOURCE_DIR}/src/Interface" "${PROJECT_SOURCE_DIR}/src/Utils"
    ${OpenCV_INCLUDE_DIRS} ${OpenMesh_INCLUDE_DIRS}
    "${THIRDPARTY}/Log/include" "${THIRDPARTY}/spdlog/include")
target_link_directories(SlamViewer PRIVATE "${THIRDPARTY}/Log/lib" "${THIRDPARTY}/spdlog/lib")
target_link_libraries(SlamViewer PRIVATE Slam glfw glad SlamViewerImGui
    Eigen3::Eigen OpenMeshCore ${OpenCV_LIBS}
    $<IF:$<CONFIG:Debug>,Log_d,Log> $<IF:$<CONFIG:Debug>,spdlogd,spdlog>)
set_target_properties(SlamViewer PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${DIST_BIN_DIR}")
add_custom_command(TARGET SlamViewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${PROJECT_SOURCE_DIR}/SlamSample/algCfg_slam.json"
        "$<TARGET_FILE_DIR:SlamViewer>/algCfg_slam.json"
    COMMAND ${CMAKE_COMMAND} -DDST="$<TARGET_FILE_DIR:SlamViewer>/SlamViewer.json" -P "${CMAKE_CURRENT_BINARY_DIR}/copy_viewer_json_if_missing.cmake")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/copy_viewer_json_if_missing.cmake"
    "if(NOT EXISTS \"\${DST}\")\n  file(COPY_FILE \"${CMAKE_CURRENT_SOURCE_DIR}/SlamViewer.json\" \"\${DST}\")\nendif()\n")
