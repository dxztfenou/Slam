# CMake build script for the Slam project
# 251220
cmake_minimum_required(VERSION 3.15)
project(Slam LANGUAGES CXX)

if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    if(DEFINED ENV{AIDITE_MAIN_THIRDPARTY})
        set(_SLAM_INSTALL_PREFIX "$ENV{AIDITE_MAIN_THIRDPARTY}/SlamInstall")
        message(STATUS "Using install prefix from AIDITE_MAIN_THIRDPARTY: ${_SLAM_INSTALL_PREFIX}")
    elseif(DEFINED ENV{AIDITE_SLAM_THIRDPARTY})
        set(_SLAM_INSTALL_PREFIX "$ENV{AIDITE_SLAM_THIRDPARTY}/SlamInstall")
        message(STATUS "AIDITE_MAIN_THIRDPARTY not set, fallback install prefix from AIDITE_SLAM_THIRDPARTY: ${_SLAM_INSTALL_PREFIX}")
    else()
        set(_SLAM_INSTALL_PREFIX "D:/code/ThirdPartyLibraries/SlamInstall")
        message(STATUS "No Aidite third-party env var set, fallback install prefix: ${_SLAM_INSTALL_PREFIX}")
    endif()
    set(CMAKE_INSTALL_PREFIX "${_SLAM_INSTALL_PREFIX}" CACHE PATH "Install path prefix." FORCE)
endif()


# --- Project Settings ---
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

add_compile_options(/wd4828)
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/source-charset:utf-8>")
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/execution-charset:utf-8>")
# Option: keep debug info in Release builds
option(RELEASE_WITH_DEBUG "Generate debug info in Release builds (keeps symbols)" OFF)
option(SLAM_RELOC_MULTI_CANDIDATE "Enable experimental macro-gated multi-candidate ReLOC path" OFF)

if(MSVC)
    # Enable multi-processor compilation for faster build times
    add_compile_options(/MP)
    if(RELEASE_WITH_DEBUG)
        # ============================================
        # RELEASE with debug symbols
        # (optimized but debuggable)
        # ============================================
        add_compile_options(
            "$<$<CONFIG:Release>:/Zi>"
            "$<$<CONFIG:Release>:/Od>"
        )
        add_link_options("$<$<CONFIG:Release>:/DEBUG:FULL>")
    else()
        # ============================================
        # RELEASE optimization settings
        # (tuned for SLAM, Eigen, numerical computation, and your CPU)
        # ============================================
        add_compile_options(
            "$<$<CONFIG:Release>:/O2>"          # Optimize for speed (more stable than /Ox)
            "$<$<CONFIG:Release>:/Ob2>"         # Aggressive function inlining
            "$<$<CONFIG:Release>:/Ot>"          # Favor fast code over small code
            "$<$<CONFIG:Release>:/fp:fast>"     # Fast-math: allows FP reordering for performance
            "$<$<CONFIG:Release>:/arch:AVX2>"   # Enable AVX2 vector instructions (your CPU supports it)
        )
    endif()

    # IMPORTANT:
    # Do NOT enable /GL (Whole Program Optimization) unless you also
    # enable /LTCG. Using /GL alone reduces optimization quality,
    # which is what caused your performance drop earlier.

    # ============================================
    # DEBUG settings
    # ============================================
    add_compile_options(
        "$<$<CONFIG:Debug>:/Od>"            # Disable optimizations
        "$<$<CONFIG:Debug>:/RTC1>"          # Runtime error checks
        "$<$<CONFIG:Debug>:/Zi>"            # Full debug information
    )
endif()

# --- Define dist output directory (distribution folder) ---
set(DIST_OUTPUT_DIR ${CMAKE_SOURCE_DIR}/dist)
if(SLAM_RELOC_MULTI_CANDIDATE)
    set(DIST_BIN_DIR ${DIST_OUTPUT_DIR}/bin-multicandidate)
    set(DIST_LIB_DIR ${DIST_OUTPUT_DIR}/lib-multicandidate)
else()
    set(DIST_BIN_DIR ${DIST_OUTPUT_DIR}/bin)
    set(DIST_LIB_DIR ${DIST_OUTPUT_DIR}/lib)
endif()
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
    RenderingFreeType
    IOGeometry
    IOLegacy
    IOPLY
)

# --- Source File Listing (All sources now under src/) ---
set(SOURCE_FILES
    # Core
    src/Core/FusionAlgoManagerTeeth.cpp
    src/Core/FusionAlgoManagerTeeth.h
    src/Core/FusionTrackInterface.cpp
    src/Core/FusionTrackInterface.h
    src/Core/TeethSlam.cpp
    src/Core/TeethSlam.h
    src/Core/Workers/AddFrameWorker.cpp
    src/Core/Workers/AddFrameWorker.h
    src/Core/Workers/FusionTrackWorker.cpp
    src/Core/Workers/FusionTrackWorker.h
    src/Core/Workers/PoseFusionWorker.cpp
    src/Core/Workers/PoseFusionWorker.h
    src/Core/Workers/RealtimeRegistWorker.cpp
    src/Core/Workers/RealtimeRegistWorker.h

    # DataStructures
    src/DataStructures/AddFrameData.h
    src/DataStructures/BaseData.cpp
    src/DataStructures/BaseData.h
    # src/DataStructures/BoundingBox.hpp
    src/DataStructures/BoundingBox.h
    src/DataStructures/BoundingBox.cpp
    src/DataStructures/Cloud.cpp
    src/DataStructures/Cloud.h
    src/DataStructures/CloudForParallel.cpp
    src/DataStructures/CloudForParallel.h
    src/DataStructures/CloudWithWeight.h
    src/DataStructures/FusionData.h
    src/DataStructures/FusionDataTeeth.cpp
    src/DataStructures/FusionDataTeeth.h
    src/DataStructures/PointImage.cpp
    src/DataStructures/PointImage.h
    src/DataStructures/Image.cpp
    src/DataStructures/Image.h
    src/DataStructures/RangeData.cpp
    src/DataStructures/RangeData.h
    src/DataStructures/RangeImage.cpp
    src/DataStructures/RangeImage.h
    src/DataStructures/RebuildData.h
    src/DataStructures/ReturnDataFusion.h
    src/DataStructures/ReturnDataFusionTeeth.h
    src/DataStructures/ReturnDataRebuild.h
    src/DataStructures/ReturnDataRebuildTeeth.cpp
    src/DataStructures/ReturnDataRebuildTeeth.h
    src/DataStructures/RigidMatrix.cpp
    src/DataStructures/RigidMatrix.h
    src/DataStructures/ScanData.h
    src/DataStructures/ScanResultData.h
    src/DataStructures/ScanResultDataTeeth.h

    # Fusion
    src/Fusion/FusionAttach.hpp
    src/Fusion/FusionParIScan.cpp
    src/Fusion/FusionParIScan.h
    src/Fusion/FusionTsdf.hpp
    src/Fusion/FusionparallelInputDataTeeth.hpp
    src/Fusion/Volume.h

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
    src/Octree/leafPool.hpp

    # Parameters
    src/Parameters/Camera/CameraInParam.cpp
    src/Parameters/Camera/CameraInParam.h
    src/Parameters/CommonParameter.cpp
    src/Parameters/CommonParameter.h
    src/Parameters/Fusion/ColorFusionPar.h
    src/Parameters/Fusion/ColorFusionParAll.h
    src/Parameters/Fusion/ColorFusionParam.h
    src/Parameters/Fusion/DeleteIslandPar.h
    src/Parameters/Fusion/FusionParameter.cpp
    src/Parameters/Fusion/FusionParameter.h
    src/Parameters/GlobalRegistration/GlobalRegistPar.h
    src/Parameters/ParamsJson.cpp
    src/Parameters/ParamsJson.h
    src/Parameters/Tracking/TrackParameter.cpp
    src/Parameters/Tracking/TrackParameter.h

    # Registration
    # Registration/Abstraction
    src/Registration/Abstraction/AllHeader.h
    src/Registration/Abstraction/Buffer.cpp
    src/Registration/Abstraction/Buffer.h
    src/Registration/Abstraction/KeyFrameSelector.cpp
    src/Registration/Abstraction/KeyFrameSelector.h
    src/Registration/Abstraction/RegistrationHelper.cpp
    src/Registration/Abstraction/RegistrationHelper.h
    src/Registration/Abstraction/RegistrationObject.cpp
    src/Registration/Abstraction/RegistrationObject.h
    src/Registration/Abstraction/RegistrationPipeline.cpp
    src/Registration/Abstraction/RegistrationPipeline.h
    src/Registration/Abstraction/RegistrationPipelineImp.cpp
    src/Registration/Abstraction/RegistrationPipelineImp.h
    src/Registration/Abstraction/Converge/DefaultConverge.cpp
    src/Registration/Abstraction/Converge/DefaultConverge.h
    src/Registration/Abstraction/DebugHelper/DumpDataStructure.cpp
    src/Registration/Abstraction/DebugHelper/DumpDataStructure.h
    src/Registration/Abstraction/Finders/FinderBaseImp.cpp
    src/Registration/Abstraction/Finders/FinderBaseImp.h
    src/Registration/Abstraction/Finders/FinderForRangeImage.cpp
    src/Registration/Abstraction/Finders/FinderForRangeImage.h
    src/Registration/Abstraction/Finders/FinderForRangeImageG.cpp
    src/Registration/Abstraction/Finders/FinderForRangeImageG.h
    src/Registration/Abstraction/GroupCuts/CutNeibors.cpp
    src/Registration/Abstraction/GroupCuts/CutNeibors.h
    src/Registration/Abstraction/GroupCuts/NullGroupCut.cpp
    src/Registration/Abstraction/GroupCuts/NullGroupCut.h
    src/Registration/Abstraction/Groupers/DefaultGrouper.cpp
    src/Registration/Abstraction/Groupers/DefaultGrouper.h
    src/Registration/Abstraction/Groupers/ExpandGrouper.cpp
    src/Registration/Abstraction/Groupers/ExpandGrouper.h
    src/Registration/Abstraction/Groupers/ExtremeNumGrouper.cpp
    src/Registration/Abstraction/Groupers/ExtremeNumGrouper.h
    src/Registration/Abstraction/Groupers/FixedGrouper.cpp
    src/Registration/Abstraction/Groupers/FixedGrouper.h
    src/Registration/Abstraction/Groupers/TeethScanGrouper.cpp
    src/Registration/Abstraction/Groupers/TeethScanGrouper.h
    src/Registration/Abstraction/Groupers/InGroupRegistration.cpp
    src/Registration/Abstraction/Groupers/InGroupRegistration.h
    src/Registration/Abstraction/InterFaces/ErrorType.h
    src/Registration/Abstraction/InterFaces/ICloud.h
    src/Registration/Abstraction/InterFaces/IConverge.h
    src/Registration/Abstraction/InterFaces/IFinder.h
    src/Registration/Abstraction/InterFaces/IGroupCut.h
    src/Registration/Abstraction/InterFaces/IGrouper.h
    src/Registration/Abstraction/InterFaces/IMatSolver.h
    src/Registration/Abstraction/InterFaces/IRegistration.h
    src/Registration/Abstraction/InterFaces/IRunningPairs.h
    src/Registration/Abstraction/ProcessCallback/ProcessCallback.cpp
    src/Registration/Abstraction/ProcessCallback/ProcessCallback.h
    src/Registration/Abstraction/Registrations/ElementBasedRegistration.cpp
    src/Registration/Abstraction/Registrations/ElementBasedRegistration.h
    src/Registration/Abstraction/RunningPairs/DefaultRunningPairs.cpp
    src/Registration/Abstraction/RunningPairs/DefaultRunningPairs.h
    src/Registration/Abstraction/RunningPairs/DynamicAppendPairs.cpp
    src/Registration/Abstraction/RunningPairs/DynamicAppendPairs.h
    src/Registration/Abstraction/RunningPairs/OnePerGroupPair.cpp
    src/Registration/Abstraction/RunningPairs/OnePerGroupPair.h
    src/Registration/Abstraction/Solvers/SparseSolver.cpp
    src/Registration/Abstraction/Solvers/SparseSolver.h
    # Registration/ContinuousReg
    src/Registration/ContinuousReg/ContinuousRegistrationImp.cpp
    src/Registration/ContinuousReg/ContinuousRegistration.cpp
    src/Registration/ContinuousReg/ContinuousRegistration.h
    src/Registration/ContinuousReg/TeethScanOpt.cpp
    src/Registration/ContinuousReg/TeethScanOpt.h
    src/Registration/ContinuousReg/Imp/CommonStructure.cpp
    src/Registration/ContinuousReg/Imp/CommonStructure.h
    src/Registration/ContinuousReg/Imp/ContinousSelectKeyFrame.cpp
    src/Registration/ContinuousReg/Imp/ContinousSelectKeyFrame.h
    src/Registration/ContinuousReg/Imp/ContinuousRegistrationDump.cpp
    src/Registration/ContinuousReg/Imp/ContinuousRegistrationDump.h
    src/Registration/ContinuousReg/Imp/ContinuousRegistrationWithKeyframe.cpp
    src/Registration/ContinuousReg/Imp/ContinuousRegistrationWithKeyframe.h
    src/Registration/ContinuousReg/Imp/ParallelContainer.cpp
    src/Registration/ContinuousReg/Imp/ParallelContainer.h
    src/Registration/ContinuousReg/Imp/SimpleArchiveConfig.h
    # Registration/Viewer
    src/Registration/Viewer/globalCallBack.cpp
    src/Registration/Viewer/globalCallBack.h
    src/Registration/Viewer/viewer.h
    # Registration/common
    src/Registration/common/AlignedStruct.h
    src/Registration/common/BitFlagVec.h
    src/Registration/common/DebugHelper.cpp
    src/Registration/common/DebugHelper.h
    src/Registration/common/commonTool.cpp
    src/Registration/common/commonTool.h
    src/Registration/common/nearestSearch.cpp
    src/Registration/common/nearestSearch.h
    src/Registration/common/SmallTools.h
    src/Registration/common/CubicContainer.h
    src/Registration/common/CubicContainer.inl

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
    src/Tracking/IcpBaseOnCam.cpp
    src/Tracking/IcpBaseOnCam.h
    src/Tracking/ParticalTrack.cpp
    src/Tracking/ParticleTrack.h
    src/Tracking/getIcpMat.cpp
    src/Tracking/getIcpMat.h

    # Utils
    src/Utils/GetSet.h
    src/Utils/RealtimeMarchingCubes.h
    src/Utils/RetVal.h
    src/Utils/Traits.h
    src/Utils/Parallel.h
    src/Utils/Parallel.cpp
    src/Utils/geometryTool.h
    src/Utils/json.hpp
    src/Utils/json_fwd.hpp
    src/Utils/tbb_include_helper.hpp
)

# --- Visual Studio Filter Generation ---
# Automatically mirror the folder layout under src/ so we never have
# to hand-maintain filter lists when files move.
source_group(
    TREE ${CMAKE_SOURCE_DIR}/src
    FILES ${SOURCE_FILES}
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
	${CMAKE_SOURCE_DIR}/src/Parameters/GlobalRegistration
    ${CMAKE_SOURCE_DIR}/src/Parameters/Tracking
    ${CMAKE_SOURCE_DIR}/src/Registration/
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/Converge
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/DebugHelper
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/Finders
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/GroupCuts
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/Groupers
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/InterFaces
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/ProcessCallback
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/Registrations
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/RunningPairs
    ${CMAKE_SOURCE_DIR}/src/Registration/Abstraction/Solvers
    ${CMAKE_SOURCE_DIR}/src/Registration/ContinuousReg
    ${CMAKE_SOURCE_DIR}/src/Registration/ContinuousReg/Imp
    ${CMAKE_SOURCE_DIR}/src/Registration/TestImp
    ${CMAKE_SOURCE_DIR}/src/Registration/Viewer
    ${CMAKE_SOURCE_DIR}/src/Registration/common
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
    ${THIRDPARTY}/FLANN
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

if(SLAM_RELOC_MULTI_CANDIDATE)
    target_compile_definitions(${PROJECT_NAME} PRIVATE SLAM_RELOC_MULTI_CANDIDATE)
endif()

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
        ${VTK_INCLUDE_DIRS}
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
        ${VTK_LIBRARIES}   # Link to VTK libraries for visualization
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

    add_custom_command(TARGET SlamSample POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/SlamSample/algPara.json"
            "$<TARGET_FILE_DIR:SlamSample>/algPara.json"
        COMMENT "Copying SlamSample algPara.json to output directory"
    )

    # --- Visual Studio Folder Organization ---
    source_group("" FILES ${SLAMSAMPLE_SOURCES})

    message(STATUS "SlamSample executable configuration:")
    message(STATUS " - Include dirs: ${DIST_INCLUDE_DIR}")
    message(STATUS " - Link dirs: ${DIST_LIB_DIR}")
    message(STATUS " - Output: ${DIST_BIN_DIR}")
    message(STATUS " - Accessible headers: SlamInterface.h ONLY")
endif()
