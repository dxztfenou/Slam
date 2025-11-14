# CMake build script for the Slam project
cmake_minimum_required(VERSION 3.15)
project(Slam LANGUAGES CXX)

# --- Project Settings ---
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

add_compile_options(/wd4828)
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/source-charset:utf-8>")
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/execution-charset:utf-8>")

# --- Multi-processor Compilation for all configurations ---
if(MSVC)
    # Enable multi-processor compilation globally (affects all targets)
    add_compile_options(/MP)
    
    # Release configuration: Maximum speed optimization
    add_compile_options(
        "$<$<CONFIG:Release>:/O2>"      # Maximum optimization (speed)
        "$<$<CONFIG:Release>:/Ob2>"     # Aggressive inlining
        "$<$<CONFIG:Release>:/Ot>"      # Favor fast code
        "$<$<CONFIG:Release>:/GL>"      # Whole program optimization
    )
    
    # Debug configuration: Disable optimization
    add_compile_options(
        "$<$<CONFIG:Debug>:/Od>"        # Disable optimization
        "$<$<CONFIG:Debug>:/RTC1>"      # Runtime error checking
    )
    
    # Debug information format
    add_compile_options(
        "$<$<CONFIG:Debug>:/ZI>"        # Program Database (Edit and Continue)
        "$<$<CONFIG:Release>:/Zi>"      # Program Database
    )
endif()

# For GCC/Clang compilers
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-pthread)
    
    # Release configuration optimization
    add_compile_options(
        "$<$<CONFIG:Release>:-O3>"      # Highest optimization level
        "$<$<CONFIG:Release>:-march=native>" # Native architecture optimization
    )
    
    # Debug configuration: Disable optimization
    add_compile_options(
        "$<$<CONFIG:Debug>:-O0>"        # Disable optimization
        "$<$<CONFIG:Debug>:-g3>"        # Debug information
    )
endif()

# --- Define dist output directory (distribution folder) ---
set(DIST_OUTPUT_DIR ${CMAKE_SOURCE_DIR}/dist)
set(DIST_BIN_DIR ${DIST_OUTPUT_DIR}/bin)
set(DIST_LIB_DIR ${DIST_OUTPUT_DIR}/lib)
set(DIST_INCLUDE_DIR ${DIST_OUTPUT_DIR}/include)

# Set output directories to dist/
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${DIST_LIB_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${DIST_LIB_DIR})
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${DIST_BIN_DIR})

message(STATUS "Slam Project Configuration:")
message(STATUS "  Output directories:")
message(STATUS "    - Archives: ${CMAKE_ARCHIVE_OUTPUT_DIRECTORY}")
message(STATUS "    - Libraries: ${CMAKE_LIBRARY_OUTPUT_DIRECTORY}")
message(STATUS "    - Binaries:  ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
message(STATUS "  Multi-processor compilation: ENABLED for all configurations")
message(STATUS "  Release optimization: MAXIMUM SPEED (/O2)")
message(STATUS "  Debug optimization: DISABLED (/Od)")

# --- Dependency Management ---
if(DEFINED ENV{AIDITE_SLAM_THIRDPARTY})
    set(THIRDPARTY "$ENV{AIDITE_SLAM_THIRDPARTY}")
    message(STATUS "Using third-party libraries from AIDITE_SLAM_THIRDPARTY: ${THIRDPARTY}")
else()
    message(FATAL_ERROR "Error: Environment variable 'AIDITE_SLAM_THIRDPARTY' is not set.")
endif()

# Configure paths for each library using the correct _DIR method
set(OpenCV_DIR "${THIRDPARTY}/opencv453/x64/vc15/lib")
set(Eigen3_DIR "${THIRDPARTY}/Eigen3/share/eigen3/cmake")
set(TBB_DIR "${THIRDPARTY}/oneapi-tbb-2022.0.0/lib/cmake/tbb")
set(OpenMesh_DIR "${THIRDPARTY}/OpenMesh/share/OpenMesh/cmake")
set(VTK_DIR "${THIRDPARTY}/VTK-9.3.0/lib/cmake/vtk-9.3")  

# Find the packages (except VTK)
find_package(OpenCV 4.5.3 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED)
find_package(OpenMesh REQUIRED)

# Find the VTK package only needed
find_package(VTK 9.3 REQUIRED COMPONENTS
    CommonCore
    CommonDataModel
    FiltersPoints
    FiltersCore
    FiltersGeneral
    FiltersGeometry
    FiltersModeling
    FiltersSources
    InteractionStyle
    RenderingCore
    RenderingOpenGL2
    IOGeometry
    IOLegacy
    IOPLY
)

# --- Source File Listing (All sources now under src/) ---
set(SOURCE_FILES
    # Core
    src/Core/Cloud.cpp
    src/Core/Cloud.h
    src/Core/CloudForParallel.cpp
    src/Core/CloudForParallel.h
    src/Core/FusionAlgoManagerTeeth.cpp
    src/Core/FusionAlgoManagerTeeth.h
    src/Core/FusionTrackInterface.cpp
    src/Core/FusionTrackInterface.h 
    src/Core/RigidMatrix.cpp
    src/Core/RigidMatrix.h
    src/Core/TeethSlam.cpp
    src/Core/TeethSlam.h

    # DataStructures
    src/DataStructures/CloudWithWeight.h
    src/DataStructures/PointImage.h
    src/DataStructures/RebuildData.h
    src/DataStructures/ReturnDataFusion.h
    src/DataStructures/ReturnDataFusionTeeth.h
    src/DataStructures/ReturnDataRebuild.h
    src/DataStructures/ReturnDataRebuildTeeth.cpp
    src/DataStructures/ReturnDataRebuildTeeth.h
    src/DataStructures/ScanData.h
    src/DataStructures/ScanResultData.h
    src/DataStructures/ScanResultDataTeeth.h

    # Fusion
    src/Fusion/FusionAttach.hpp
    src/Fusion/FusionparallelInputDataTeeth.hpp
    src/Fusion/FusionParIScan.cpp
    src/Fusion/FusionParIScan.h
    src/Fusion/FusionTsdf.hpp
    src/Fusion/Volume.h
    src/Fusion/Data/AddFrameData.h
    src/Fusion/Data/FusionData.h
    src/Fusion/Data/FusionDataTeeth.cpp
    src/Fusion/Data/FusionDataTeeth.h
    src/Fusion/Workers/AddFrameWorker.cpp
    src/Fusion/Workers/AddFrameWorker.h
    src/Fusion/Workers/FusionTrackWorker.cpp
    src/Fusion/Workers/FusionTrackWorker.h
    src/Fusion/Workers/PoseFusionWorker.cpp
    src/Fusion/Workers/PoseFusionWorker.h

    # Interface
    src/Interface/SlamInterface.cpp
    src/Interface/SlamInterface.h

    # IO
    src/IO/LoadDataTeeth.cpp
    src/IO/LoadDataTeeth.h
    src/IO/MtBuffer.h
    src/IO/RawDataQueue.cpp
    src/IO/RawDataQueue.h
    src/IO/Semaphore.h
    src/IO/SlamBuffer.hpp
    src/IO/SynchronizedQueue.hpp

    # Octree
    src/Octree/BottomTreeCoordShiftAndLeafShift.h
    src/Octree/BottomTreeCoordShiftAndLeafShift8leaf.h
    src/Octree/Leaf.hpp
    src/Octree/leafPool.hpp
    src/Octree/LeafTSDFTeeth.cpp
    src/Octree/LeafTSDFTeeth.h
    src/Octree/MCDataDefines.h
    src/Octree/MiddelTree.cpp
    src/Octree/MiddleNodeNeighbors.h
    src/Octree/MiddleTree.h
    src/Octree/Octree.hpp
    src/Octree/RayCastCloud.h
    src/Octree/RayCastNormal.h
    src/Octree/RayCastPoint.h
    src/Octree/RayDelete.h
    src/Octree/TopTree.cpp
    src/Octree/TopTree.h

    # Parameters
    src/Parameters/CommonParameter.cpp
    src/Parameters/CommonParameter.h
    src/Parameters/ParamsJson.cpp
    src/Parameters/ParamsJson.h
    src/Parameters/Camera/CameraInParam.cpp
    src/Parameters/Camera/CameraInParam.h
    src/Parameters/Fusion/ColorFusionPar.h
    src/Parameters/Fusion/ColorFusionParAll.h
    src/Parameters/Fusion/ColorFusionParam.h
    src/Parameters/Fusion/DeleteIslandPar.h
    src/Parameters/Fusion/FusionParameter.cpp
    src/Parameters/Fusion/FusionParameter.h
    src/Parameters/Tracking/ContinuousRegistration.h
    src/Parameters/Tracking/RealtimeRegistPar.h
    src/Parameters/Tracking/TrackParameter.cpp
    src/Parameters/Tracking/TrackParameter.h

    # ReLoc
    src/ReLoc/ReLOC.cpp
    src/ReLoc/ReLOC.h
    src/ReLoc/ReLOC_Hough.cpp
    src/ReLoc/ReLOC_Hough.h
    src/ReLoc/ReLOC_LRF.cpp
    src/ReLoc/ReLOC_LRF.h
    src/ReLoc/ReLOC_RANSAC.cpp
    src/ReLoc/ReLOC_RANSAC.h
    src/ReLoc/ReLOC_utils.cpp
    src/ReLoc/ReLOC_utils.h

    # Tracking
    src/Tracking/Count_one_particle_tbb.cpp
    src/Tracking/Count_one_particle_tbb.h
    src/Tracking/getIcpMat.cpp
    src/Tracking/getIcpMat.h
    src/Tracking/IcpBaseOnCam.cpp
    src/Tracking/IcpBaseOnCam.h
    src/Tracking/ParticalTrack.cpp
    src/Tracking/ParticleTrack.h
    src/Tracking/RangeImageHalf.cpp
    src/Tracking/RangeImageHalf.h
    src/Tracking/RealtimeRegistWorker.cpp
    src/Tracking/RealtimeRegistWorker.h

    # Utils
    src/Utils/json.hpp
    src/Utils/json_fwd.hpp
    src/Utils/RealtimeMarchingCubes.h
    src/Utils/RetVal.h
    src/Utils/tbb_include_helper.hpp
)

# --- Visual Studio Filter Generation (Manual & Robust with src/ paths) ---
source_group("Core" FILES 
    src/Core/Cloud.cpp src/Core/Cloud.h 
    src/Core/CloudForParallel.cpp src/Core/CloudForParallel.h 
    src/Core/FusionAlgoManagerTeeth.cpp src/Core/FusionAlgoManagerTeeth.h 
    src/Core/FusionTrackInterface.cpp src/Core/FusionTrackInterface.h 
    src/Core/RigidMatrix.cpp src/Core/RigidMatrix.h 
    src/Core/TeethSlam.cpp src/Core/TeethSlam.h
)

source_group("DataStructures" FILES 
    src/DataStructures/CloudWithWeight.h 
    src/DataStructures/PointImage.h 
    src/DataStructures/RebuildData.h 
    src/DataStructures/ReturnDataFusion.h 
    src/DataStructures/ReturnDataFusionTeeth.h 
    src/DataStructures/ReturnDataRebuild.h 
    src/DataStructures/ReturnDataRebuildTeeth.cpp 
    src/DataStructures/ReturnDataRebuildTeeth.h 
    src/DataStructures/ScanData.h 
    src/DataStructures/ScanResultData.h 
    src/DataStructures/ScanResultDataTeeth.h
)

source_group("Fusion" FILES 
    src/Fusion/FusionAttach.hpp 
    src/Fusion/FusionparallelInputDataTeeth.hpp 
    src/Fusion/FusionParIScan.cpp 
    src/Fusion/FusionParIScan.h 
    src/Fusion/FusionTsdf.hpp 
    src/Fusion/Volume.h
)

source_group("Fusion\\Workers" FILES 
    src/Fusion/Workers/AddFrameWorker.cpp 
    src/Fusion/Workers/AddFrameWorker.h 
    src/Fusion/Workers/FusionTrackWorker.cpp 
    src/Fusion/Workers/FusionTrackWorker.h 
    src/Fusion/Workers/PoseFusionWorker.cpp 
    src/Fusion/Workers/PoseFusionWorker.h
)

source_group("Fusion\\Data" FILES 
    src/Fusion/Data/AddFrameData.h 
    src/Fusion/Data/FusionData.h 
    src/Fusion/Data/FusionDataTeeth.cpp 
    src/Fusion/Data/FusionDataTeeth.h
)

source_group("Interface" FILES 
    src/Interface/SlamInterface.cpp 
    src/Interface/SlamInterface.h
)

source_group("IO" FILES 
    src/IO/LoadDataTeeth.cpp 
    src/IO/LoadDataTeeth.h 
    src/IO/MtBuffer.h 
    src/IO/RawDataQueue.cpp 
    src/IO/RawDataQueue.h 
    src/IO/Semaphore.h 
    src/IO/SlamBuffer.hpp 
    src/IO/SynchronizedQueue.hpp
)

source_group("Octree" FILES 
    src/Octree/BottomTreeCoordShiftAndLeafShift.h 
    src/Octree/BottomTreeCoordShiftAndLeafShift8leaf.h 
    src/Octree/Leaf.hpp 
    src/Octree/leafPool.hpp 
    src/Octree/LeafTSDFTeeth.cpp 
    src/Octree/LeafTSDFTeeth.h 
    src/Octree/MCDataDefines.h 
    src/Octree/MiddelTree.cpp 
    src/Octree/MiddleNodeNeighbors.h 
    src/Octree/MiddleTree.h 
    src/Octree/Octree.hpp 
    src/Octree/RayCastCloud.h 
    src/Octree/RayCastNormal.h 
    src/Octree/RayCastPoint.h 
    src/Octree/RayDelete.h 
    src/Octree/TopTree.cpp 
    src/Octree/TopTree.h
)

source_group("Parameters" FILES 
    src/Parameters/CommonParameter.cpp 
    src/Parameters/CommonParameter.h 
    src/Parameters/ParamsJson.cpp 
    src/Parameters/ParamsJson.h
)

source_group("Parameters\\Camera" FILES 
    src/Parameters/Camera/CameraInParam.cpp 
    src/Parameters/Camera/CameraInParam.h
)

source_group("Parameters\\Fusion" FILES 
    src/Parameters/Fusion/ColorFusionPar.h 
    src/Parameters/Fusion/ColorFusionParAll.h 
    src/Parameters/Fusion/ColorFusionParam.h 
    src/Parameters/Fusion/DeleteIslandPar.h 
    src/Parameters/Fusion/FusionParameter.cpp 
    src/Parameters/Fusion/FusionParameter.h
)

source_group("Parameters\\Tracking" FILES 
    src/Parameters/Tracking/ContinuousRegistration.h 
    src/Parameters/Tracking/RealtimeRegistPar.h 
    src/Parameters/Tracking/TrackParameter.cpp 
    src/Parameters/Tracking/TrackParameter.h
)

source_group("ReLoc" FILES 
    src/ReLoc/ReLOC.cpp 
    src/ReLoc/ReLOC.h 
    src/ReLoc/ReLOC_Hough.cpp 
    src/ReLoc/ReLOC_Hough.h 
    src/ReLoc/ReLOC_LRF.cpp 
    src/ReLoc/ReLOC_LRF.h 
    src/ReLoc/ReLOC_RANSAC.cpp 
    src/ReLoc/ReLOC_RANSAC.h 
    src/ReLoc/ReLOC_utils.cpp 
    src/ReLoc/ReLOC_utils.h
)

source_group("Tracking" FILES 
    src/Tracking/Count_one_particle_tbb.cpp 
    src/Tracking/Count_one_particle_tbb.h 
    src/Tracking/getIcpMat.cpp 
    src/Tracking/getIcpMat.h 
    src/Tracking/IcpBaseOnCam.cpp 
    src/Tracking/IcpBaseOnCam.h 
    src/Tracking/ParticalTrack.cpp 
    src/Tracking/ParticleTrack.h 
    src/Tracking/RangeImageHalf.cpp 
    src/Tracking/RangeImageHalf.h 
    src/Tracking/RealtimeRegistWorker.cpp 
    src/Tracking/RealtimeRegistWorker.h
)

source_group("Utils" FILES 
    src/Utils/json.hpp 
    src/Utils/json_fwd.hpp 
    src/Utils/RealtimeMarchingCubes.h 
    src/Utils/RetVal.h 
    src/Utils/tbb_include_helper.hpp
)

# --- Library Target ---
add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES})

# --- Set output library name with debug suffix ---
set_target_properties(${PROJECT_NAME} PROPERTIES
    DEBUG_POSTFIX "d"
)

# --- Target Properties: Include Directories and Links ---
target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/Core
    ${CMAKE_SOURCE_DIR}/src/DataStructures
    ${CMAKE_SOURCE_DIR}/src/Fusion
    ${CMAKE_SOURCE_DIR}/src/Fusion/Data
    ${CMAKE_SOURCE_DIR}/src/Fusion/Workers
    ${CMAKE_SOURCE_DIR}/src/Interface
    ${CMAKE_SOURCE_DIR}/src/IO
    ${CMAKE_SOURCE_DIR}/src/Octree
    ${CMAKE_SOURCE_DIR}/src/Parameters
    ${CMAKE_SOURCE_DIR}/src/Parameters/Camera
    ${CMAKE_SOURCE_DIR}/src/Parameters/Fusion
    ${CMAKE_SOURCE_DIR}/src/Parameters/Tracking
    ${CMAKE_SOURCE_DIR}/src/ReLoc
    ${CMAKE_SOURCE_DIR}/src/Tracking
    ${CMAKE_SOURCE_DIR}/src/Utils
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${TBB_INCLUDE_DIRS}
    ${OpenMesh_INCLUDE_DIRS}
    ${VTK_INCLUDE_DIRS}
    ${THIRDPARTY}/spdlog/include
    ${THIRDPARTY}/Log/include
)

target_link_directories(${PROJECT_NAME} PUBLIC 
    ${THIRDPARTY}/spdlog/lib
    ${THIRDPARTY}/Log/lib
)

target_link_libraries(${PROJECT_NAME} PUBLIC
    ${OpenCV_LIBS}
    Eigen3::Eigen
    TBB::tbb
    OpenMeshCore
    OpenMeshTools
    ${VTK_LIBRARIES}
    $<IF:$<CONFIG:Debug>,spdlogd,spdlog>
    $<IF:$<CONFIG:Debug>,Log_d,Log>
)

string(CONCAT COMMON_PATH
  "${THIRDPARTY}/oneapi-tbb-2022.0.0/redist/intel64/vc14;"
  "${THIRDPARTY}/opencv453/x64/vc15/bin;"
  "${THIRDPARTY}/OpenMesh;"
  "${THIRDPARTY}/Log/lib;"
  "${THIRDPARTY}/VTK-9.3.0/bin;"
)

set_target_properties(${PROJECT_NAME} PROPERTIES
    VS_DEBUGGER_ENVIRONMENT "PATH=${COMMON_PATH}$ENV{PATH}"
)

# --- Target Properties: Compile Definitions ---
target_compile_definitions(${PROJECT_NAME} PRIVATE 
    SLAMDLL_EXPORTS 
    _USE_MATH_DEFINES
)

# --- Create dist directories and copy public header ---
file(MAKE_DIRECTORY 
    ${DIST_BIN_DIR} 
    ${DIST_LIB_DIR} 
    ${DIST_INCLUDE_DIR}
)

# Copy public header to dist/include after build
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy
        ${CMAKE_SOURCE_DIR}/src/Interface/SlamInterface.h
        ${DIST_INCLUDE_DIR}/SlamInterface.h
    COMMENT "Copying SlamInterface.h to dist/include"
)

# --- Installation Rules ---
install(
    TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    LIBRARY DESTINATION lib
)

install(
    FILES src/Interface/SlamInterface.h
    DESTINATION include/Slam
)

# ============================================================================
# --- SlamSample Executable Project (Integrated) ---
# ============================================================================

# --- Find SlamSample Source Files ---
file(GLOB_RECURSE SLAMSAMPLE_SOURCES 
    "SlamSample/*.cpp"
    "SlamSample/*.h"
)

# Display message if source files found
if(SLAMSAMPLE_SOURCES)
    message(STATUS "Found SlamSample source files: ${SLAMSAMPLE_SOURCES}")
else()
    message(WARNING "No SlamSample source files found. Skipping SlamSample build.")
endif()

# Only create SlamSample executable if source files exist
if(SLAMSAMPLE_SOURCES)
    # --- Configure GoogleTest ---
    set(GTest_DIR "${THIRDPARTY}/googletest/lib/cmake/GTest")
    message(STATUS "GoogleTest directory: ${GTest_DIR}")
    
    find_package(GTest REQUIRED)
    message(STATUS "GoogleTest found: ${GTest_FOUND}")
    message(STATUS "GoogleTest includes: ${GTEST_INCLUDE_DIRS}")
    message(STATUS "GoogleTest libraries: ${GTEST_LIBRARIES}")
    
    # --- Create SlamSample Executable ---
    add_executable(SlamSample ${SLAMSAMPLE_SOURCES})
    
    # --- SlamSample Include Directories ---
    # ONLY include the public API header from dist/include
    # DO NOT include any internal Slam headers
    target_include_directories(SlamSample PRIVATE
        ${DIST_INCLUDE_DIR}
        ${OpenCV_INCLUDE_DIRS}
        ${THIRDPARTY}/spdlog/include
        ${THIRDPARTY}/Log/include
        ${GTEST_INCLUDE_DIRS}
    )
    
    # --- SlamSample Link Directories ---
    target_link_directories(SlamSample PRIVATE
        ${DIST_LIB_DIR}
        ${THIRDPARTY}/spdlog/lib
        ${THIRDPARTY}/Log/lib
    )
    
    # --- SlamSample Link Libraries ---
    target_link_libraries(SlamSample PRIVATE
        ${PROJECT_NAME}    # Link to Slam library
        ${OpenCV_LIBS}     # Link to OpenCV libraries
        GTest::gtest
        GTest::gtest_main
        $<IF:$<CONFIG:Debug>,spdlogd,spdlog>
        $<IF:$<CONFIG:Debug>,Log_d,Log>
    )
    
    set_target_properties(SlamSample PROPERTIES
        VS_DEBUGGER_ENVIRONMENT "PATH=${COMMON_PATH}$ENV{PATH}"
    )
    
    # --- SlamSample Output Settings ---
    set_target_properties(SlamSample PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${DIST_BIN_DIR}
        DEBUG_POSTFIX "d"
    )
    
    # --- SlamSample Compile Definitions ---
    target_compile_definitions(SlamSample PRIVATE 
        _USE_MATH_DEFINES 
        _CONSOLE
    )
    
    # --- SlamSample Dependency ---
    add_dependencies(SlamSample ${PROJECT_NAME})

    # --- Visual Studio Folder Organization ---
    source_group("" FILES ${SLAMSAMPLE_SOURCES})
    
    message(STATUS "SlamSample executable configuration:")
    message(STATUS " - Include dirs: ${DIST_INCLUDE_DIR}")
    message(STATUS " - Link dirs: ${DIST_LIB_DIR}")
    message(STATUS " - Output: ${DIST_BIN_DIR}")
    message(STATUS " - Accessible headers: SlamInterface.h ONLY")
    message(STATUS " - GoogleTest: ENABLED")
endif()