# CMake build script for the Slam project
cmake_minimum_required(VERSION 3.15)
project(Slam LANGUAGES CXX)

# --- Project Settings ---
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

# Set output directories
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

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
set(VTK_DIR "${THIRDPARTY}/VTK-9.3.0/lib/cmake/vtk")
set(OpenMesh_DIR "${THIRDPARTY}/OpenMesh/share/OpenMesh/cmake")

# Find the packages
find_package(OpenCV 4.5.3 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED)
find_package(VTK 9.3 REQUIRED)
find_package(OpenMesh REQUIRED)

# Get OpenMesh include directories if not set by find_package
if(NOT OpenMesh_INCLUDE_DIRS)
    set(OpenMesh_INCLUDE_DIRS "${THIRDPARTY}/OpenMesh/include")
endif()

# --- Source File Listing (Manual & Robust with CORRECTED paths) ---
set(SOURCE_FILES
    # Core
    Core/Cloud.cpp
    Core/Cloud.h
    Core/CloudForParallel.cpp
    Core/CloudForParallel.h
    Core/RigidMatrix.cpp
    Core/RigidMatrix.h
    Core/TeethSlam.cpp
    Core/TeethSlam.h

    # DataStructures
    DataStructures/CloudWithWeight.h
    DataStructures/PointImage.h
    DataStructures/RebuildData.h
    DataStructures/ReturnDataFusion.h
    DataStructures/ReturnDataFusionTeeth.h
    DataStructures/ReturnDataRebuild.h
    DataStructures/ReturnDataRebuildTeeth.cpp
    DataStructures/ReturnDataRebuildTeeth.h
    DataStructures/ScanData.h
    DataStructures/ScanResultData.h
    DataStructures/ScanResultDataTeeth.h
    DataStructures/Volume.h

    # Fusion
	Fusion/FusionAttach.hpp
    Fusion/FusionparallelInputDataTeeth.hpp
    Fusion/FusionParIScan.cpp
    Fusion/FusionParIScan.h
    Fusion/FusionTrackInterface.cpp
    Fusion/FusionTrackInterface.h
    Fusion/FusionTsdf.hpp
	Fusion/Data/AddFrameData.h
    Fusion/Data/FusionData.h
    Fusion/Data/FusionDataTeeth.cpp
    Fusion/Data/FusionDataTeeth.h
    Fusion/Manager/FusionAlgoManagerTeeth.cpp
    Fusion/Manager/FusionAlgoManagerTeeth.h
    Fusion/Workers/AddFrameWorker.cpp
    Fusion/Workers/AddFrameWorker.h
    Fusion/Workers/FusionTrackWorker.cpp
    Fusion/Workers/FusionTrackWorker.h
    Fusion/Workers/PoseFusionWorker.cpp
    Fusion/Workers/PoseFusionWorker.h

    # Interface
    Interface/SlamInterface.cpp
    Interface/SlamInterface.h

    # IO
    IO/LoadDataTeeth.cpp
    IO/LoadDataTeeth.h
    IO/MtBuffer.h
    IO/RawDataQueue.cpp
    IO/RawDataQueue.h
    IO/Semaphore.h
    IO/SlamBuffer.hpp
    IO/SynchronizedQueue.hpp

    # Octree
    Octree/BottomTreeCoordShiftAndLeafShift.h
    Octree/BottomTreeCoordShiftAndLeafShift8leaf.h
    Octree/Leaf.hpp
    Octree/leafPool.hpp
    Octree/LeafTSDFTeeth.cpp
    Octree/LeafTSDFTeeth.h
    Octree/MCDataDefines.h
    Octree/MiddelTree.cpp
    Octree/MiddleNodeNeighbors.h
    Octree/MiddleTree.h
    Octree/Octree.hpp
    Octree/RayCastCloud.h
    Octree/RayCastNormal.h
    Octree/RayCastPoint.h
    Octree/RayDelete.h
    Octree/TopTree.cpp
    Octree/TopTree.h

    # Parameters
    Parameters/CommonParameter.cpp
    Parameters/CommonParameter.h
    Parameters/ParamsJson.cpp
    Parameters/ParamsJson.h
    Parameters/Camera/CameraInParam.cpp
    Parameters/Camera/CameraInParam.h
    Parameters/Fusion/ColorFusionPar.h
    Parameters/Fusion/ColorFusionParAll.h
    Parameters/Fusion/ColorFusionParam.h
    Parameters/Fusion/DeleteIslandPar.h
    Parameters/Fusion/FusionParameter.cpp
    Parameters/Fusion/FusionParameter.h
    Parameters/Tracking/ContinuousRegistration.h
    Parameters/Tracking/RealtimeRegistPar.h
    Parameters/Tracking/TrackParameter.cpp
    Parameters/Tracking/TrackParameter.h

    # ReLoc
    ReLoc/ReLOC.cpp
    ReLoc/ReLOC.h
    ReLoc/ReLOC_Hough.cpp
    ReLoc/ReLOC_Hough.h
    ReLoc/ReLOC_LRF.cpp
    ReLoc/ReLOC_LRF.h
    ReLoc/ReLOC_RANSAC.cpp
    ReLoc/ReLOC_RANSAC.h
    ReLoc/ReLOC_utils.cpp
    ReLoc/ReLOC_utils.h

    # Tracking
    Tracking/Count_one_particle_tbb.cpp
    Tracking/Count_one_particle_tbb.h
    Tracking/getIcpMat.cpp
    Tracking/getIcpMat.h
    Tracking/IcpBaseOnCam.cpp
    Tracking/IcpBaseOnCam.h
    Tracking/ParticalTrack.cpp
    Tracking/ParticleTrack.h
    Tracking/RangeImageHalf.cpp
    Tracking/RangeImageHalf.h
    Tracking/RealtimeRegistWorker.cpp
    Tracking/RealtimeRegistWorker.h

    # Utils
    Utils/json.hpp
    Utils/json_fwd.hpp
    Utils/RealtimeMarchingCubes.h
    Utils/RetVal.h
    Utils/tbb_include_helper.hpp
)

# --- Visual Studio Filter Generation (Manual & Robust with CORRECTED paths) ---
source_group("Core" FILES Core/Cloud.cpp Core/Cloud.h Core/CloudForParallel.cpp Core/CloudForParallel.h Core/RigidMatrix.cpp Core/RigidMatrix.h Core/TeethSlam.cpp Core/TeethSlam.h)
source_group("DataStructures" FILES DataStructures/CloudWithWeight.h DataStructures/PointImage.h DataStructures/RebuildData.h DataStructures/ReturnDataFusion.h DataStructures/ReturnDataFusionTeeth.h DataStructures/ReturnDataRebuild.h DataStructures/ReturnDataRebuildTeeth.cpp DataStructures/ReturnDataReBuildTeeth.h DataStructures/ScanData.h DataStructures/ScanResultData.h DataStructures/ScanResultDataTeeth.h DataStructures/Volume.h)
source_group("Fusion" FILES Fusion/AddFrameData.h Fusion/FusionAttach.hpp Fusion/FusionData.h Fusion/FusionDataTeeth.cpp Fusion/FusionDataTeeth.h Fusion/FusionparallelInputDataTeeth.hpp Fusion/FusionParIScan.cpp Fusion/FusionParIScan.h Fusion/FusionTrackInterface.cpp Fusion/FusionTrackInterface.h Fusion/FusionTsdf.hpp)
source_group("Fusion\\Manager" FILES Fusion/Manager/FusionAlgoManagerTeeth.cpp Fusion/Manager/FusionAlgoManagerTeeth.h)
source_group("Fusion\\Workers" FILES Fusion/Workers/AddFrameWorker.cpp Fusion/Workers/AddFrameWorker.h Fusion/Workers/FusionTrackWorker.cpp Fusion/Workers/FusionTrackWorker.h Fusion/Workers/PoseFusionWorker.cpp Fusion/Workers/PoseFusionWorker.h)
source_group("Interface" FILES Interface/SlamInterface.cpp Interface/SlamInterface.h)
source_group("IO" FILES IO/LoadDataTeeth.cpp IO/LoadDataTeeth.h IO/MtBuffer.h IO/RawDataQueue.cpp IO/RawDataQueue.h IO/Semaphore.h IO/SlamBuffer.hpp IO/SynchronizedQueue.hpp)
source_group("Octree" FILES Octree/BottomTreeCoordShiftAndLeafShift.h Octree/BottomTreeCoordShiftAndLeafShift8leaf.h Octree/Leaf.hpp Octree/leafPool.hpp Octree/LeafTSDFTeeth.cpp Octree/LeafTSDFTeeth.h Octree/MCDataDefines.h Octree/MiddelTree.cpp Octree/MiddleNodeNeighbors.h Octree/MiddleTree.h Octree/Octree.hpp Octree/RayCastCloud.h Octree/RayCastNormal.h Octree/RayCastPoint.h Octree/RayDelete.h Octree/TopTree.cpp Octree/TopTree.h)
source_group("Parameters" FILES Parameters/CommonParameter.cpp Parameters/CommonParameter.h Parameters/ParamsJson.cpp Parameters/ParamsJson.h)
source_group("Parameters\\Camera" FILES Parameters/Camera/CameraInParam.cpp Parameters/Camera/CameraInParam.h)
source_group("Parameters\\Fusion" FILES Parameters/Fusion/ColorFusionPar.h Parameters/Fusion/ColorFusionParAll.h Parameters/Fusion/ColorFusionParam.h Parameters/Fusion/DeleteIslandPar.h Parameters/Fusion/FusionParameter.cpp Parameters/Fusion/FusionParameter.h)
source_group("Parameters\\Tracking" FILES Parameters/Tracking/ContinuousRegistration.h Parameters/Tracking/RealtimeRegistPar.h Parameters/Tracking/TrackParameter.cpp Parameters/Tracking/TrackParameter.h)
source_group("ReLoc" FILES ReLoc/ReLOC.cpp ReLoc/ReLOC.h ReLoc/ReLOC_Hough.cpp ReLoc/ReLOC_Hough.h ReLoc/ReLOC_LRF.cpp ReLoc/ReLOC_LRF.h ReLoc/ReLOC_RANSAC.cpp ReLoc/ReLOC_RANSAC.h ReLoc/ReLOC_utils.cpp ReLoc/ReLOC_utils.h)
source_group("Tracking" FILES Tracking/Count_one_particle_tbb.cpp Tracking/Count_one_particle_tbb.h Tracking/getIcpMat.cpp Tracking/getIcpMat.h Tracking/IcpBaseOnCam.cpp Tracking/IcpBaseOnCam.h Tracking/ParticalTrack.cpp Tracking/ParticleTrack.h Tracking/RangeImageHalf.cpp Tracking/RangeImageHalf.h Tracking/RealtimeRegistWorker.cpp Tracking/RealtimeRegistWorker.h)
source_group("Utils" FILES Utils/json.hpp Utils/json_fwd.hpp Utils/RealtimeMarchingCubes.h Utils/RetVal.h Utils/tbb_include_helper.hpp)

# --- Library Target ---
add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES})

# --- Set output library name with debug suffix ---
set_target_properties(${PROJECT_NAME} PROPERTIES
    DEBUG_POSTFIX "d"
)

# --- Target Properties: Include Directories and Links ---
target_include_directories(${PROJECT_NAME} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
	${CMAKE_CURRENT_SOURCE_DIR}/Core
    ${CMAKE_CURRENT_SOURCE_DIR}/DataStructures
    ${CMAKE_CURRENT_SOURCE_DIR}/Fusion
	${CMAKE_CURRENT_SOURCE_DIR}/Fusion/Data
    ${CMAKE_CURRENT_SOURCE_DIR}/Fusion/Manager
    ${CMAKE_CURRENT_SOURCE_DIR}/Fusion/Workers
  ${CMAKE_CURRENT_SOURCE_DIR}/Interface
    ${CMAKE_CURRENT_SOURCE_DIR}/IO
    ${CMAKE_CURRENT_SOURCE_DIR}/Octree
    ${CMAKE_CURRENT_SOURCE_DIR}/Parameters
    ${CMAKE_CURRENT_SOURCE_DIR}/Parameters/Camera
    ${CMAKE_CURRENT_SOURCE_DIR}/Parameters/Fusion
	${CMAKE_CURRENT_SOURCE_DIR}/Parameters/Tracking
	${CMAKE_CURRENT_SOURCE_DIR}/ReLoc
    ${CMAKE_CURRENT_SOURCE_DIR}/Tracking
    ${CMAKE_CURRENT_SOURCE_DIR}/Utils
    ${OpenCV_INCLUDE_DIRS}
	${EIGEN3_INCLUDE_DIRS}
    ${TBB_INCLUDE_DIRS}
    ${OpenMesh_INCLUDE_DIRS}
    ${VTK_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} PRIVATE
	${OpenCV_LIBS}
    Eigen3::Eigen
    TBB::tbb
    OpenMeshCore
    OpenMeshTools
    ${VTK_LIBRARIES}
)

# --- Target Properties: Compile Definitions ---
target_compile_definitions(${PROJECT_NAME} PRIVATE SLAMDLL_EXPORTS _USE_MATH_DEFINES)

# --- Installation Rules (Optional) ---
install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
)

install(
  FILES Interface/SlamInterface.h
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
    # --- Create SlamSample Executable ---
    add_executable(SlamSample ${SLAMSAMPLE_SOURCES})
    
    # --- SlamSample Include Directories ---
    target_include_directories(SlamSample PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/SlamSample
      ${CMAKE_CURRENT_SOURCE_DIR}/Interface
    )
    
    # --- SlamSample Link Directories ---
    target_link_directories(SlamSample PRIVATE
        ${CMAKE_BINARY_DIR}/bin
        ${CMAKE_BINARY_DIR}/lib
    )
    
    # --- SlamSample Link Libraries ---
    target_link_libraries(SlamSample PRIVATE
        ${PROJECT_NAME}  # Link to Slam library
  ${OpenCV_LIBS}   # Link to OpenCV libraries
    )
    
    # --- SlamSample Output Settings ---
    set_target_properties(SlamSample PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
        DEBUG_POSTFIX "d"
    )
	
	# --- SlamSample Compile Definitions ---
	target_compile_definitions(SlamSample PRIVATE _USE_MATH_DEFINES)
    
    # --- SlamSample Dependency ---
    add_dependencies(SlamSample ${PROJECT_NAME})
    
    # --- Visual Studio Folder Organization ---
    source_group("" FILES ${SLAMSAMPLE_SOURCES})
    
    message(STATUS "SlamSample executable will be built as: SlamSample (Debug: SlamSampled.exe, Release: SlamSample.exe)")
endif()
