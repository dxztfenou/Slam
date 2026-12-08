# CMake build script for the Slam project
# 251220
cmake_minimum_required(VERSION 3.15)

option(SLAM_ENABLE_CUDA "Enable the Tracking V3 CUDA backend" ON)
option(SLAM_ENABLE_FCGF "Enable optional FCGF registration for Tracking V3" OFF)
option(BUILD_SLAM_VIEWER "Build the standalone OpenGL point cloud viewer" OFF)

if(SLAM_ENABLE_CUDA)
    project(Slam LANGUAGES CXX CUDA)
else()
    project(Slam LANGUAGES CXX)
endif()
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
if(SLAM_ENABLE_CUDA)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)
    set(CMAKE_CUDA_EXTENSIONS OFF)
    set(CMAKE_CUDA_RUNTIME_LIBRARY Shared)
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
        set(CMAKE_CUDA_ARCHITECTURES native CACHE STRING
            "CUDA architectures for optional Tracking V3 CUDA kernels")
    endif()
endif()
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:/wd4828>")
add_compile_options("$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:MSVC>>:/source-charset:utf-8>")
add_compile_options("$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:MSVC>>:/execution-charset:utf-8>")
# Option: keep debug info in Release builds
option(RELEASE_WITH_DEBUG "Generate debug info in Release builds (keeps symbols)" OFF)
option(SLAM_RELOC_MULTI_CANDIDATE "Enable experimental macro-gated multi-candidate ReLOC path" OFF)

if(MSVC)
    # Enable multi-processor compilation for faster build times
    add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:/MP>")
    if(RELEASE_WITH_DEBUG)
        # ============================================
        # RELEASE with debug symbols
        # (optimized but debuggable)
        # ============================================
        add_compile_options(
            "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Release>>:/Zi>"
            "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Release>>:/Od>"
        )
        add_link_options("$<$<CONFIG:Release>:/DEBUG:FULL>")
    else()
        # ============================================
        # RELEASE optimization settings
        # (tuned for SLAM, Eigen, numerical computation, and your CPU)
        # ============================================
        add_compile_options(
            "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Release>>:/O2>"          # Optimize for speed (more stable than /Ox)
            "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Release>>:/Ob2>"         # Aggressive function inlining
            "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Release>>:/Ot>"          # Favor fast code over small code
            "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Release>>:/fp:fast>"     # Fast-math: allows FP reordering for performance
            "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Release>>:/arch:AVX2>"   # Enable AVX2 vector instructions (your CPU supports it)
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
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Debug>>:/Od>"            # Disable optimizations
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Debug>>:/RTC1>"          # Runtime error checks
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CONFIG:Debug>>:/Zi>"            # Full debug information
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
    set(THIRDPARTY_RAW "$ENV{AIDITE_SLAM_THIRDPARTY}")
    file(TO_CMAKE_PATH "${THIRDPARTY_RAW}" THIRDPARTY)
    message(STATUS "Using third-party libraries from AIDITE_SLAM_THIRDPARTY: ${THIRDPARTY_RAW}")
else()
    message(FATAL_ERROR "Error: Environment variable 'AIDITE_SLAM_THIRDPARTY' is not set.")
endif()

# Configure paths for each library using the correct _DIR method
set(OpenCV_DIR "${THIRDPARTY}/opencv453/x64/vc15/lib")
set(Eigen3_DIR "${THIRDPARTY}/Eigen3/share/eigen3/cmake")
set(TBB_DIR "${THIRDPARTY}/oneapi-tbb-2022.0.0/lib/cmake/tbb")
set(OpenMesh_DIR "${THIRDPARTY}/OpenMesh/share/OpenMesh/cmake")
set(VTK_DIR "${THIRDPARTY}/VTK-9.3.0/lib/cmake/vtk-9.3")
set(PCL_DIR "${THIRDPARTY}/PCL 1.14.1/cmake")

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
option(SLAM_BUILD_GTSAM_DIAGNOSTICS "Build standalone frozen Tracking V3 graph diagnostics" OFF)
if(SLAM_BUILD_GTSAM_DIAGNOSTICS)
    find_package(GTSAM 4.2.0 EXACT CONFIG REQUIRED)
    add_executable(TrackingV3GtsamReplay tests/TrackingV3GtsamReplay.cpp)
    target_include_directories(TrackingV3GtsamReplay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(TrackingV3GtsamReplay PRIVATE gtsam)
    if(WIN32)
        target_link_libraries(TrackingV3GtsamReplay PRIVATE bcrypt)
    endif()
    if(MSVC)
        # GTSAM's Eigen objects cross the static-library ABI. Match the package's
        # default x64 SSE2 alignment; the product's /arch:AVX2 would change it.
        set_property(TARGET TrackingV3GtsamReplay PROPERTY COMPILE_OPTIONS /fp:precise /utf-8)
        set_property(TARGET TrackingV3GtsamReplay PROPERTY VS_GLOBAL_VcpkgEnabled false)
        target_compile_definitions(TrackingV3GtsamReplay PRIVATE NOMINMAX BOOST_ALL_NO_LIB)
    endif()
endif()
find_package(PCL 1.14.1 REQUIRED COMPONENTS registration)
if(SLAM_BUILD_GTSAM_DIAGNOSTICS)
    # PCL's config adds its own Eigen include at directory scope. Only the
    # Eigen target exported by the chosen GTSAM package belongs in this tool.
    set_property(TARGET TrackingV3GtsamReplay PROPERTY INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/src)
endif()
if(SLAM_ENABLE_CUDA)
    find_package(CUDAToolkit REQUIRED)
endif()
foreach(_slam_pcl_definition IN LISTS PCL_DEFINITIONS)
    add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:${_slam_pcl_definition}>")
endforeach()

# --- Source File Listing (All sources now under src/) ---
set(TRACKING_V3_LEGACY_DEPENDENCY_SOURCES
    src/DataStructures/BaseData.cpp
    src/DataStructures/Cloud.cpp
    src/DataStructures/CloudForParallel.cpp
    src/DataStructures/PointImage.cpp
    src/DataStructures/RigidMatrix.cpp
    src/IO/RawDataQueue.cpp
    src/Octree/LeafTSDFTeeth.cpp
    src/Octree/MiddelTree.cpp
    src/Octree/TopTree.cpp
    src/Parameters/Camera/CameraInParam.cpp
    src/Tracking/Count_one_particle_tbb.cpp
    src/Tracking/getIcpMat.cpp
    src/Tracking/IcpBaseOnCam.cpp
    src/Tracking/ParticalTrack.cpp
    src/ReLoc/ReLOC.cpp
    src/ReLoc/ReLOC_Hough.cpp
    src/ReLoc/ReLOC_LRF.cpp
    src/ReLoc/ReLOC_RANSAC.cpp
    src/ReLoc/ReLOC_utils.cpp
)

set(TRACKING_V3_SHARED_SOURCES
    src/TrackingV3/Align/LegacyIcpReferenceAligner.cpp
    src/TrackingV3/Align/PriorPoseFineAligner.cpp
    src/TrackingV3/Backend/ComputeBackend.cpp
    src/TrackingV3/Backend/CpuBackend.cpp
    src/TrackingV3/Backend/CudaBackend.cpp
    src/TrackingV3/Backend/CudaDeviceFrameCache.cpp
    src/TrackingV3/Backend/CudaOrderedReferenceQuality.cpp
    src/TrackingV3/Backend/CudaRuntimeAvailability.cpp
    src/TrackingV3/Backend/CudaTsdfSurfaceState.cpp
    src/TrackingV3/Align/CudaColoredFineAligner.cpp
    src/TrackingV3/Backend/CudaTsdfIntegrationPrepass.cpp
    src/TrackingV3/Coarse/CoarsePointCloudExtractor.cpp
    src/TrackingV3/Coarse/CudaNdtCoarseAligner.cpp
    src/TrackingV3/Coarse/GpuCoarseAligners.cpp
    src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.cpp
    src/TrackingV3/Commit/HistoryStateCommitStage.cpp
    src/TrackingV3/Commit/AcceptedFrameMapProjections.cpp
    src/TrackingV3/Commit/AcceptedFrameStore.cpp
    src/TrackingV3/Commit/AcceptedFrameCommitCoordinator.cpp
    src/TrackingV3/Commit/AcceptedFrameProjections.cpp
    src/TrackingV3/FrameIngressStage.cpp
    src/TrackingV3/History/InMemoryFrameHistory.cpp
    src/TrackingV3/Init/HighestConfidencePoseInitializer.cpp
    src/TrackingV3/Lifecycle/ScanLifecycleStateMachine.cpp
    src/TrackingV3/Map/FusionEligibilityPolicy.cpp
    src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp
    src/TrackingV3/Map/PointCloudSurfaceMap.cpp
    src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp
    src/TrackingV3/Metrics/CollectingTrackingMetricsSink.cpp
    src/TrackingV3/Metrics/StreamingTrackingMetricsSink.cpp
    src/TrackingV3/Optimization/GraphTypes.cpp
    src/TrackingV3/Optimization/FrozenPoseGraph.cpp
    src/TrackingV3/Optimization/LoopClosureTypes.cpp
    src/TrackingV3/Optimization/OptimizationScheduler.cpp
    src/TrackingV3/Optimization/RevisitSubmaps.cpp
    src/TrackingV3/Optimization/SubmapRevisitVerifier.cpp
    src/TrackingV3/Optimization/FcgfRevisitProposer.cpp
    src/TrackingV3/Optimization/BatchEndLoopClosure.cpp
    src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp
    src/TrackingV3/Pipeline/DefaultTrackingPipelineComponents.cpp
    src/TrackingV3/Pose/LegacyParticlePoseAdapter.cpp
    src/TrackingV3/Pose/SequentialSurfacePoseProvider.cpp
    src/TrackingV3/Preprocess/PassThroughPreprocessStage.cpp
    src/TrackingV3/Preprocess/SurfaceFrameIslandFilter.cpp
    src/TrackingV3/Publish/CollectingResultPublisher.cpp
    src/TrackingV3/Publish/StreamingResultPublisher.cpp
    src/TrackingV3/Prior/DiagnosticMotionPriorEstimator.cpp
    src/TrackingV3/Prior/KinematicTrajectoryFilter.cpp
    src/TrackingV3/Reference/MatureSurfaceAnchorIndex.cpp
    src/TrackingV3/Prior/LkMotionPriorEstimator.cpp
    src/TrackingV3/Prior/SequentialMotionPriorEstimator.cpp
    src/TrackingV3/Quality/StaticFrameQualityEvaluator.cpp
    src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp
    src/TrackingV3/Recovery/FcgfReLOCAdapter.cpp
    src/TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.cpp
    src/TrackingV3/Reference/CudaResidentReferenceQuality.cpp
    src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp
    src/TrackingV3/Reference/SurfaceMapReferenceProvider.cpp
    src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp
    src/TrackingV3/Reference/TrackingReferenceOctreeWorker.cpp
    src/TrackingV3/Runner/TrackingV3ContractRunner.cpp
    src/TrackingV3/Runner/TrackingV3ContractRunnerCli.cpp
    src/TrackingV3/Runtime/SourceDrivenTrackingRuntime.cpp
    src/TrackingV3/Runtime/TrackingV3ComponentGraph.cpp
    src/TrackingV3/Runtime/TrackingV3Config.cpp
    src/TrackingV3/Runtime/TrackingV3OnlineLoop.cpp
    src/TrackingV3/Runtime/TrackingV3SessionFactory.cpp
    src/TrackingV3/Source/ScannerSurfaceFrameSource.cpp
    src/TrackingV3/Source/SyntheticSurfaceFrameSource.cpp
    src/TrackingV3/Surface/LegacyPointImageSurfaceAdapter.cpp
    src/TrackingV3/Surface/LegacyOrderedSurfaceAccess.cpp
    src/TrackingV3/Surface/LegacyPointImageTensorBuilder.cpp
    src/TrackingV3/Surface/LegacyRangeImageSurfaceAdapter.cpp
    src/TrackingV3/Surface/FrameStorage.cpp
    src/TrackingV3/Surface/SparseFrameInput.cpp
    src/TrackingV3/Surface/OrderedSurfaceAccess.cpp
    src/TrackingV3/Surface/ScannerSurfaceFrameAdapter.cpp
    src/TrackingV3/Surface/SurfaceFrame.cpp
    src/TrackingV3/Surface/SurfaceStorage.cpp
    src/TrackingV3/Surface/SurfaceTensor.cpp
    src/TrackingV3/TrackingFacade.cpp
    src/TrackingV3/TrackingSession.cpp
    src/TrackingV3/Validate/SurfacePoseValidator.cpp
    src/TrackingV3/Workflow/TrackingModeStateMachine.cpp
    src/TrackingV3/Workflow/AttemptPlanner.cpp
    src/TrackingV3/Workflow/AttemptExecutor.cpp
    src/TrackingV3/Workflow/CandidateSelector.cpp
    src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.cpp
    src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.cpp
    src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp
    src/TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.cpp
    src/TrackingV3/Workflow/RejectedFrameWorkflow.cpp
    src/TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.cpp
    src/TrackingV3/Workflow/RecoveryAttemptEligibility.cpp
    src/TrackingV3/Workflow/TrackingReferenceRequestFactory.cpp
    src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp
    src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp
    src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp
    src/TrackingV3/Workflow/InitialAttemptWorkflow.cpp
)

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
    src/DataStructures/BaseData.h
    # src/DataStructures/BoundingBox.hpp
    src/DataStructures/BoundingBox.h
    src/DataStructures/BoundingBox.cpp
    src/DataStructures/Cloud.h
    src/DataStructures/CloudForParallel.h
    src/DataStructures/CloudWithWeight.h
    src/DataStructures/FusionData.h
    src/DataStructures/FusionDataTeeth.cpp
    src/DataStructures/FusionDataTeeth.h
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
    src/IO/RawDataQueue.h
    src/IO/Semaphore.h
    src/IO/SlamBuffer.hpp
    src/IO/SynchronizedQueue.hpp

    # Octree
    src/Octree/BottomTreeCoordShiftAndLeafShift.h
    src/Octree/BottomTreeCoordShiftAndLeafShift8leaf.h
    src/Octree/Leaf.hpp
    src/Octree/LeafTSDFTeeth.h
    src/Octree/MCDataDefines.h
    src/Octree/MiddleNodeNeighbors.h
    src/Octree/MiddleTree.h
    src/Octree/Octree.hpp
    src/Octree/RayCastCloud.h
    src/Octree/RayCastNormal.h
    src/Octree/RayCastPoint.h
    src/Octree/RayDelete.h
    src/Octree/TopTree.h
    src/Octree/leafPool.hpp

    # Parameters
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
    src/ReLoc/ReLOC.h
    src/ReLoc/ReLOC_Hough.h
    src/ReLoc/ReLOC_LRF.h
    src/ReLoc/ReLOC_RANSAC.h
    src/ReLoc/ReLOC_utils.h

    # Tracking
    src/Tracking/Count_one_particle_tbb.h
    src/Tracking/IcpBaseOnCam.h
    src/Tracking/ParticleTrack.h
    ${TRACKING_V3_LEGACY_DEPENDENCY_SOURCES}
    src/Tracking/getIcpMat.h
    src/TrackingV3/Align/AlignmentTypes.h
    src/TrackingV3/Align/FineAligner.h
    src/TrackingV3/Align/LegacyIcpReferenceAligner.h
    src/TrackingV3/Align/PriorPoseFineAligner.h
    src/TrackingV3/Backend/ComputeBackend.h
    src/TrackingV3/Backend/CpuBackend.h
    src/TrackingV3/Backend/CudaBackend.h
    src/TrackingV3/Backend/CudaDeviceFrameCache.h
    src/TrackingV3/Backend/CudaOrderedReferenceQuality.h
    src/TrackingV3/Backend/CudaRuntimeAvailability.h
    src/TrackingV3/Backend/CudaTsdfSurfaceState.h
    src/TrackingV3/Backend/CudaTsdfKernelApi.h
    src/TrackingV3/Align/CudaColoredFineAligner.h
    src/TrackingV3/Align/CudaColoredFineKernelApi.h
    src/TrackingV3/Backend/CudaTsdfIntegrationPrepass.h
    src/TrackingV3/Backend/DeviceFrameCache.h
    src/TrackingV3/Backend/GpuResourceManager.h
    src/TrackingV3/Backend/GpuResourceTypes.h
    src/TrackingV3/Coarse/CoarseAligner.h
    src/TrackingV3/Coarse/CoarseAlignmentTypes.h
    src/TrackingV3/Coarse/CoarseAligner.h
    src/TrackingV3/Coarse/CoarseAlignmentTypes.h
    src/TrackingV3/Coarse/CoarsePointCloudExtractor.h
    src/TrackingV3/Coarse/CudaNdtCoarseAligner.h
    src/TrackingV3/Coarse/CudaNdtKernelApi.h
    src/TrackingV3/Coarse/GpuCoarseAligners.h
    src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h
    src/TrackingV3/Commit/HistoryStateCommitStage.h
    src/TrackingV3/Commit/AcceptedFrameMapProjections.h
    src/TrackingV3/Commit/AcceptedFrameStore.h
    src/TrackingV3/Commit/AcceptedFrameCommitCoordinator.h
    src/TrackingV3/Commit/AcceptedFrameProjections.h
    src/TrackingV3/Commit/StateCommitStage.h
    src/TrackingV3/Commit/StateCommitTypes.h
    src/TrackingV3/FrameIngressStage.h
    src/TrackingV3/History/FrameHistory.h
    src/TrackingV3/History/FrameHistoryTypes.h
    src/TrackingV3/History/InMemoryFrameHistory.h
    src/TrackingV3/Init/HighestConfidencePoseInitializer.h
    src/TrackingV3/Init/PoseInitializer.h
    src/TrackingV3/Init/PoseInitializerTypes.h
    src/TrackingV3/Lifecycle/ScanLifecycleStateMachine.h
    src/TrackingV3/Map/FusionEligibilityPolicy.h
    src/TrackingV3/Map/LegacyOctreeTsdfBackend.h
    src/TrackingV3/Map/PointCloudSurfaceMap.h
    src/TrackingV3/Map/SurfaceCorrespondenceMap.h
    src/TrackingV3/Map/SurfaceMap.h
    src/TrackingV3/Map/SurfaceMapTypes.h
    src/TrackingV3/Map/SurfacePointSetMap.h
    src/TrackingV3/Map/TrackingFusionSurfaceMap.h
    src/TrackingV3/Metrics/CollectingTrackingMetricsSink.h
    src/TrackingV3/Metrics/StreamingTrackingMetricsSink.h
    src/TrackingV3/Metrics/TrackingMetricsSink.h
    src/TrackingV3/Metrics/TrackingMetricsTypes.h
    src/TrackingV3/Optimization/GraphTypes.h
    src/TrackingV3/Optimization/OptimizationScheduler.h
    src/TrackingV3/Optimization/OptimizationTypes.h
    src/TrackingV3/Pipeline/BasicTrackingPipeline.h
    src/TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h
    src/TrackingV3/Pipeline/TrackingPipeline.h
    src/TrackingV3/Pipeline/TrackingPipelineTypes.h
    src/TrackingV3/Pose/LegacyParticlePoseAdapter.h
    src/TrackingV3/Pose/SequentialSurfacePoseProvider.h
    src/TrackingV3/Pose/SurfacePoseProvider.h
    src/TrackingV3/Preprocess/PassThroughPreprocessStage.h
    src/TrackingV3/Preprocess/PreprocessStage.h
    src/TrackingV3/Preprocess/PreprocessTypes.h
    src/TrackingV3/Preprocess/SurfaceFrameIslandFilter.h
    src/TrackingV3/Publish/CollectingResultPublisher.h
    src/TrackingV3/Publish/ResultPublisher.h
    src/TrackingV3/Publish/ResultPublisherTypes.h
    src/TrackingV3/Publish/StreamingResultPublisher.h
    src/TrackingV3/Prior/MotionPriorEstimator.h
    src/TrackingV3/Prior/KinematicTrajectoryFilter.h
    src/TrackingV3/Reference/MatureSurfaceAnchorIndex.h
    src/TrackingV3/Prior/MotionPriorTypes.h
    src/TrackingV3/Prior/DiagnosticMotionPriorEstimator.h
    src/TrackingV3/Prior/LkMotionPriorEstimator.h
    src/TrackingV3/Prior/SequentialMotionPriorEstimator.h
    src/TrackingV3/Quality/FrameQualityEvaluator.h
    src/TrackingV3/Quality/FrameQualityTypes.h
    src/TrackingV3/Quality/StaticFrameQualityEvaluator.h
    src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h
    src/TrackingV3/Recovery/ReLOCAdapter.h
    src/TrackingV3/Recovery/ReLOCTypes.h
    src/TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h
    src/TrackingV3/Reference/CudaResidentReferenceQuality.h
    src/TrackingV3/Reference/CudaResidentTrackingMapBackend.h
    src/TrackingV3/Reference/ReferenceProvider.h
    src/TrackingV3/Reference/ReferenceTypes.h
    src/TrackingV3/Reference/SurfaceMapReferenceProvider.h
    src/TrackingV3/Reference/TrackingReferenceDiagnostics.h
    src/TrackingV3/Reference/TrackingReferenceMapService.h
    src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.h
    src/TrackingV3/Reference/TrackingReferenceOctreeWorker.h
    src/TrackingV3/Runner/TrackingV3ContractRunner.h
    src/TrackingV3/Runner/TrackingV3ContractRunnerCli.h
    src/TrackingV3/Runtime/SourceDrivenTrackingRuntime.h
    src/TrackingV3/Runtime/TrackingV3ComponentGraph.h
    src/TrackingV3/Runtime/TrackingV3Config.h
    src/TrackingV3/Runtime/TrackingV3Runtime.cpp
    src/TrackingV3/Runtime/TrackingV3Runtime.h
    src/TrackingV3/Runtime/TrackingV3SessionFactory.h
    src/TrackingV3/Source/FrameSourceDiagnostics.h
    src/TrackingV3/Source/ScannerSurfaceFrameSource.h
    src/TrackingV3/Source/SurfaceFrameSource.h
    src/TrackingV3/Source/SyntheticSurfaceFrameSource.h
    src/TrackingV3/Surface/LegacyPointImageSurfaceAdapter.h
    src/TrackingV3/Surface/LegacyOrderedSurfaceAccess.h
    src/TrackingV3/Surface/LegacyPointImageTensorBuilder.h
    src/TrackingV3/Surface/LegacyRangeImageSurfaceAdapter.h
    src/TrackingV3/Surface/FrameStorage.h
    src/TrackingV3/Surface/SparseFrameInput.h
    src/TrackingV3/Surface/OrderedSurfaceAccess.h
    src/TrackingV3/Surface/ScannerSurfaceFrameAdapter.h
    src/TrackingV3/Surface/SurfaceFrame.h
    src/TrackingV3/Surface/SurfaceStorage.h
    src/TrackingV3/Surface/SurfaceTensor.h
    src/TrackingV3/Surface/SurfaceTypes.h
    src/TrackingV3/Surface/SurfaceView.h
    src/TrackingV3/RetValAdapter.h
    src/TrackingV3/TrackingFacade.h
    src/TrackingV3/TrackingResult.h
    src/TrackingV3/TrackingSession.h
    src/TrackingV3/TrackingStatusCode.h
    src/TrackingV3/TrackingTypes.h
    src/TrackingV3/Validate/PoseValidator.h
    src/TrackingV3/Validate/SurfacePoseValidator.h
    src/TrackingV3/Workflow/TrackingModeStateMachine.h
    src/TrackingV3/Workflow/AttemptPlanner.h
    src/TrackingV3/Workflow/AttemptExecutor.h
    src/TrackingV3/Workflow/AttemptTypes.h
    src/TrackingV3/Workflow/CandidateSelector.h
    src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.h
    src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.h
    src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.h
    src/TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.h
    src/TrackingV3/Workflow/RejectedFrameWorkflow.h
    src/TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.h
    src/TrackingV3/Workflow/RecoveryAttemptEligibility.h
    src/TrackingV3/Workflow/TrackingReferenceRequestFactory.h
    src/TrackingV3/Workflow/RecoveryAttemptWorkflow.h
    src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.h
    src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.h
    ${TRACKING_V3_SHARED_SOURCES}
    src/TrackingV3/Workflow/InitialAttemptWorkflow.h
    src/TrackingV3/Validate/ValidationTypes.h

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

if(SLAM_ENABLE_CUDA)
    add_library(TrackingV3CudaKernels STATIC
        src/TrackingV3/Backend/CudaOrderedReferenceQuality.cu
        src/TrackingV3/Backend/CudaTsdfIntegrationPrepass.cu
        src/TrackingV3/Backend/CudaTsdfSurfaceState.cu
        src/TrackingV3/Align/CudaColoredFineAligner.cu
        src/TrackingV3/Coarse/CudaNdtCoarseAligner.cu
    )
    target_include_directories(TrackingV3CudaKernels PRIVATE
        ${CMAKE_SOURCE_DIR}/src
    )
    target_compile_definitions(TrackingV3CudaKernels PRIVATE
        AIDITE_SLAM_TRACKING_V3_WITH_CUDA=1
    )
    target_link_libraries(TrackingV3CudaKernels PUBLIC CUDA::cudart)
    set_target_properties(TrackingV3CudaKernels PROPERTIES
        CUDA_STANDARD 17
        CUDA_STANDARD_REQUIRED ON
        CUDA_EXTENSIONS OFF
        CUDA_RUNTIME_LIBRARY Shared
        FOLDER "TrackingV3"
    )
    source_group(
        TREE ${CMAKE_SOURCE_DIR}/src
        FILES
            src/TrackingV3/Backend/CudaOrderedReferenceQuality.cu
            src/TrackingV3/Backend/CudaTsdfIntegrationPrepass.cu
            src/TrackingV3/Backend/CudaTsdfSurfaceState.cu
            src/TrackingV3/Align/CudaColoredFineAligner.cu
            src/TrackingV3/Coarse/CudaNdtCoarseAligner.cu
    )
endif()

# Compile the registration sources against the inference-only SDK.
add_library(TrackingV3Fcgf STATIC src/TrackingV3/Fcgf/FcgfDescriptorIndex.cpp)
target_include_directories(TrackingV3Fcgf PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(TrackingV3Fcgf PUBLIC Eigen3::Eigen)
if(SLAM_ENABLE_FCGF)
    if(NOT SLAM_ENABLE_CUDA)
        message(FATAL_ERROR "SLAM_ENABLE_FCGF requires SLAM_ENABLE_CUDA")
    endif()
    if(EXISTS "${THIRDPARTY}/tensorrt_fcgf_1103/include/aidite_fcgf/inference.h")
        set(_fcgf_default_root "${THIRDPARTY}/tensorrt_fcgf_1103")
    else()
        set(_fcgf_default_root "${THIRDPARTY}/tensorrt_fcgf")
    endif()
    set(AIDITE_FCGF_ROOT "${_fcgf_default_root}" CACHE PATH "Aidite FCGF inference SDK")
    set(_fcgf_bin "${AIDITE_FCGF_ROOT}/bin")
    foreach(_fcgf_file IN ITEMS include/aidite_fcgf/inference.h lib/aidite_fcgf.lib
            bin/aidite_fcgf.dll bin/aidite_fcgf_plugin.dll bin/spconv.dll)
        if(NOT EXISTS "${AIDITE_FCGF_ROOT}/${_fcgf_file}")
            message(FATAL_ERROR "Missing FCGF SDK file: ${AIDITE_FCGF_ROOT}/${_fcgf_file}")
        endif()
    endforeach()
    file(GLOB _fcgf_inference_dlls "${_fcgf_bin}/nvinfer_[0-9]*.dll")
    if(NOT _fcgf_inference_dlls)
        message(FATAL_ERROR "Missing TensorRT runtime in ${_fcgf_bin}")
    endif()
    set(_fcgf_src "${CMAKE_CURRENT_SOURCE_DIR}/src/TrackingV3/Fcgf/Registration")
    target_sources(TrackingV3Fcgf PRIVATE
        "${_fcgf_src}/api.cpp"
        "${_fcgf_src}/FGR.cpp"
        "${_fcgf_src}/gpu_feature_matching.cu"
        "${_fcgf_src}/GpuPointSampler.cu"
        "${_fcgf_src}/GpuVoxelizer.cu")
    target_include_directories(TrackingV3Fcgf PRIVATE "${_fcgf_src}" "${AIDITE_FCGF_ROOT}/include")
    target_compile_definitions(TrackingV3Fcgf PRIVATE
        NOMINMAX AIDITE_TRACKING_V3_WITH_FCGF=1 AIDITE_FCGF_DEFAULT_MODEL_DIR="${_fcgf_bin}/model")
    target_link_libraries(TrackingV3Fcgf PRIVATE
        "${AIDITE_FCGF_ROOT}/lib/aidite_fcgf.lib" TBB::tbb CUDA::cudart CUDA::cublas)
    file(GLOB _fcgf_cuda_dlls "${CUDAToolkit_BIN_DIR}/cudart64*.dll"
        "${CUDAToolkit_BIN_DIR}/cublas64*.dll" "${CUDAToolkit_BIN_DIR}/cublasLt64*.dll")
    set(TRACKING_V3_FCGF_RUNTIME_DLLS
        "${_fcgf_bin}/aidite_fcgf.dll" "${_fcgf_bin}/aidite_fcgf_plugin.dll"
        "${_fcgf_bin}/spconv.dll" ${_fcgf_inference_dlls} ${_fcgf_cuda_dlls})
    if(EXISTS "${_fcgf_bin}/model")
        set(TRACKING_V3_FCGF_MODEL_DIR "${_fcgf_bin}/model")
    endif()
endif()

# --- Library Target ---
add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES})
target_link_libraries(${PROJECT_NAME} PRIVATE TrackingV3Fcgf)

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
    ${PCL_INCLUDE_DIRS}
    ${THIRDPARTY}/spdlog/include
    ${THIRDPARTY}/Log/include
    ${THIRDPARTY}/FLANN
)

target_link_directories(${PROJECT_NAME} PUBLIC
    ${THIRDPARTY}/spdlog/lib
    ${THIRDPARTY}/Log/lib
    ${PCL_LIBRARY_DIRS}
)

target_link_libraries(${PROJECT_NAME} PUBLIC
    ${OpenCV_LIBS}
    Eigen3::Eigen
    TBB::tbb
    OpenMeshCore
    OpenMeshTools
    ${VTK_LIBRARIES}
    ${PCL_LIBRARIES}
    $<IF:$<CONFIG:Debug>,spdlogd,spdlog>
    $<IF:$<CONFIG:Debug>,Log_d,Log>
)

if(SLAM_ENABLE_CUDA)
    target_link_libraries(${PROJECT_NAME} PUBLIC CUDA::cudart)
    target_link_libraries(${PROJECT_NAME} PRIVATE TrackingV3CudaKernels)
    target_compile_definitions(${PROJECT_NAME} PRIVATE
        AIDITE_SLAM_TRACKING_V3_WITH_CUDA=1
    )
endif()

string(CONCAT COMMON_PATH
  "${THIRDPARTY}/oneapi-tbb-2022.0.0/redist/intel64/vc14;"
  "${THIRDPARTY}/opencv453/x64/vc15/bin;"
  "${THIRDPARTY}/OpenMesh;"
  "${THIRDPARTY}/Log/lib;"
  "${THIRDPARTY}/VTK-9.3.0/bin;"
  "${THIRDPARTY}/PCL 1.14.1/bin;"
  "${THIRDPARTY}/PCL 1.14.1/3rdParty/FLANN/bin;"
  "${THIRDPARTY}/PCL 1.14.1/3rdParty/Qhull/bin;"
)

set(SLAM_LEGACY_RUNTIME_DIR "D:/code/slam/dist/bin/Release" CACHE PATH
    "Optional legacy Slam runtime directory used as a DLL fallback on local Windows builds")

set(SLAM_RUNTIME_DLLS)
foreach(_runtime_glob IN ITEMS
    "${THIRDPARTY}/opencv453/x64/vc15/bin/opencv_world*.dll"
    "${THIRDPARTY}/oneapi-tbb-2022.0.0/redist/intel64/vc14/tbb*.dll"
    "${THIRDPARTY}/OpenMesh/OpenMesh*.dll"
    "${THIRDPARTY}/Log/lib/Log*.dll"
    "${THIRDPARTY}/VTK-9.3.0/bin/vtk*.dll"
    "${THIRDPARTY}/VTK-9.3.0/bin/VTK*.dll"
    "${THIRDPARTY}/PCL 1.14.1/bin/pcl_*.dll"
    "${THIRDPARTY}/PCL 1.14.1/3rdParty/FLANN/bin/flann*.dll"
    "${THIRDPARTY}/PCL 1.14.1/3rdParty/Qhull/bin/qhull*.dll"
)
    file(GLOB _runtime_dlls CONFIGURE_DEPENDS "${_runtime_glob}")
    list(APPEND SLAM_RUNTIME_DLLS ${_runtime_dlls})
endforeach()

if(EXISTS "${SLAM_LEGACY_RUNTIME_DIR}")
    foreach(_runtime_glob IN ITEMS
        "${SLAM_LEGACY_RUNTIME_DIR}/opencv_world*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/tbb*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/OpenMesh*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/Log*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/vtk*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/VTK*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/pcl_*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/flann*.dll"
        "${SLAM_LEGACY_RUNTIME_DIR}/qhull*.dll"
    )
        file(GLOB _runtime_dlls CONFIGURE_DEPENDS "${_runtime_glob}")
        list(APPEND SLAM_RUNTIME_DLLS ${_runtime_dlls})
    endforeach()
endif()

if(SLAM_RUNTIME_DLLS)
    list(REMOVE_DUPLICATES SLAM_RUNTIME_DLLS)
endif()

function(copy_slam_runtime_dlls target_name)
    if(SLAM_RUNTIME_DLLS OR TRACKING_V3_FCGF_RUNTIME_DLLS)
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${SLAM_RUNTIME_DLLS} ${TRACKING_V3_FCGF_RUNTIME_DLLS}
                "$<TARGET_FILE_DIR:${target_name}>"
            COMMENT "Copying Slam runtime DLL dependencies"
        )
    endif()
    if(TRACKING_V3_FCGF_MODEL_DIR)
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${TRACKING_V3_FCGF_MODEL_DIR}"
                "$<TARGET_FILE_DIR:${target_name}>/model"
            COMMENT "Copying FCGF model directory"
        )
    endif()
endfunction()

set_target_properties(${PROJECT_NAME} PROPERTIES
    VS_DEBUGGER_ENVIRONMENT "PATH=${COMMON_PATH}$ENV{PATH}"
)

# --- Target Properties: Compile Definitions ---
target_compile_definitions(${PROJECT_NAME} PRIVATE
    SLAMDLL_EXPORTS
    _USE_MATH_DEFINES
    AIDITE_SLAM_TRACKING_V3_HAS_PCL=1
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
copy_slam_runtime_dlls(${PROJECT_NAME})

option(SLAM_BUILD_CONTRACT_TESTS "Build lightweight Slam contract tests" ON)
if(SLAM_BUILD_CONTRACT_TESTS AND SLAM_ENABLE_FCGF)
    add_executable(TrackingV3FcgfContract tests/TrackingV3FcgfContract.cpp)
    target_include_directories(TrackingV3FcgfContract PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
    target_link_libraries(TrackingV3FcgfContract PRIVATE TrackingV3Fcgf)
    copy_slam_runtime_dlls(TrackingV3FcgfContract)
endif()

# 已并入 TRACKING_V3_SHARED_SOURCES，保留空变量避免外部引用报错
set(TRACKING_V3_REVISIT_DIAGNOSTIC_SOURCES)

if(SLAM_BUILD_CONTRACT_TESTS)
    set(TRACKING_V3_CONTRACT_SOURCES
        ${TRACKING_V3_LEGACY_DEPENDENCY_SOURCES}
        ${TRACKING_V3_SHARED_SOURCES}
    )

    add_executable(TrackingV3ContractTest
        ${TRACKING_V3_CONTRACT_SOURCES}
        ${TRACKING_V3_REVISIT_DIAGNOSTIC_SOURCES}
        tests/TrackingV3ContractTest.cpp
        tests/TrackingV3AcceptedFrameStoreContract.cpp
        tests/TrackingV3BackendResourceContract.cpp
        tests/TrackingV3CoreContract.cpp
        tests/TrackingV3FrameIngressContract.cpp
        tests/TrackingV3FusionCadenceContract.cpp
        tests/TrackingV3GraphOptimizationContract.cpp
        tests/TrackingV3ReferenceStrategyContract.cpp
        tests/TrackingV3PoseAlignContract.cpp
        tests/TrackingV3ProjectionContract.cpp
        tests/TrackingV3ConcretePipelineContract.cpp
        tests/TrackingV3LegacyTsdfContract.cpp
        tests/TrackingV3HistoryCommitContract.cpp
        tests/TrackingV3LifecycleConfigContract.cpp
        tests/TrackingV3MetricsContract.cpp
        tests/TrackingV3RejectingComponentContract.cpp
        tests/TrackingV3PublishContract.cpp
        tests/TrackingV3RuntimeRunnerContract.cpp
        tests/TrackingV3SurfaceAdapterContract.cpp
        tests/TrackingV3ResidentMapContract.cpp
        tests/TrackingV3SurfaceMapContract.cpp
        tests/TrackingV3WorkflowContract.cpp
        tests/TrackingV3CoarseValidationContract.cpp
        tests/TrackingV3PipelineBehaviorContract.cpp
        tests/TrackingV3PipelineRetryContract.cpp
        tests/TrackingV3RelocPipelineContract.cpp
        tests/TrackingV3RecoveryPipelineContract.cpp
    )

    target_include_directories(TrackingV3ContractTest PRIVATE
        ${CMAKE_SOURCE_DIR}/src
        ${CMAKE_SOURCE_DIR}/src/DataStructures
        ${CMAKE_SOURCE_DIR}/src/Fusion
        ${CMAKE_SOURCE_DIR}/src/Interface
        ${CMAKE_SOURCE_DIR}/src/IO
        ${CMAKE_SOURCE_DIR}/src/Octree
        ${CMAKE_SOURCE_DIR}/src/Parameters
        ${CMAKE_SOURCE_DIR}/src/Parameters/Camera
        ${CMAKE_SOURCE_DIR}/src/Parameters/Fusion
        ${CMAKE_SOURCE_DIR}/src/ReLoc
        ${CMAKE_SOURCE_DIR}/src/Utils
        ${OpenCV_INCLUDE_DIRS}
        ${TBB_INCLUDE_DIRS}
        ${OpenMesh_INCLUDE_DIRS}
        ${VTK_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS}
        ${THIRDPARTY}/spdlog/include
        ${THIRDPARTY}/Log/include
    )
    target_link_directories(TrackingV3ContractTest PRIVATE
        ${THIRDPARTY}/spdlog/lib
        ${THIRDPARTY}/Log/lib
        ${PCL_LIBRARY_DIRS}
    )
    target_compile_definitions(TrackingV3ContractTest PRIVATE
        _USE_MATH_DEFINES
        AIDITE_SLAM_TRACKING_V3_HAS_PCL=1
    )
    if(SLAM_ENABLE_CUDA)
        target_compile_definitions(TrackingV3ContractTest PRIVATE
            AIDITE_SLAM_TRACKING_V3_WITH_CUDA=1
        )
    endif()
    target_link_libraries(TrackingV3ContractTest PRIVATE
        TrackingV3Fcgf
        ${OpenCV_LIBS}
        TBB::tbb
        OpenMeshCore
        OpenMeshTools
        ${VTK_LIBRARIES}
        ${PCL_LIBRARIES}
        $<IF:$<CONFIG:Debug>,spdlogd,spdlog>
        $<IF:$<CONFIG:Debug>,Log_d,Log>
    )
    if(SLAM_ENABLE_CUDA)
        target_link_libraries(TrackingV3ContractTest PRIVATE CUDA::cudart TrackingV3CudaKernels)
    endif()

    set_target_properties(TrackingV3ContractTest PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${DIST_BIN_DIR}
        DEBUG_POSTFIX "d"
    )
    copy_slam_runtime_dlls(TrackingV3ContractTest)

    add_executable(TrackingV3ContractRunner
        ${TRACKING_V3_CONTRACT_SOURCES}
        tools/tracking_v3_contract_runner/TrackingV3ContractRunnerMain.cpp
    )

    target_include_directories(TrackingV3ContractRunner PRIVATE
        ${CMAKE_SOURCE_DIR}/src
        ${CMAKE_SOURCE_DIR}/src/DataStructures
        ${CMAKE_SOURCE_DIR}/src/Fusion
        ${CMAKE_SOURCE_DIR}/src/Interface
        ${CMAKE_SOURCE_DIR}/src/IO
        ${CMAKE_SOURCE_DIR}/src/Octree
        ${CMAKE_SOURCE_DIR}/src/Parameters
        ${CMAKE_SOURCE_DIR}/src/Parameters/Camera
        ${CMAKE_SOURCE_DIR}/src/Parameters/Fusion
        ${CMAKE_SOURCE_DIR}/src/ReLoc
        ${CMAKE_SOURCE_DIR}/src/Utils
        ${OpenCV_INCLUDE_DIRS}
        ${TBB_INCLUDE_DIRS}
        ${OpenMesh_INCLUDE_DIRS}
        ${VTK_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS}
        ${THIRDPARTY}/spdlog/include
        ${THIRDPARTY}/Log/include
    )
    target_link_directories(TrackingV3ContractRunner PRIVATE
        ${THIRDPARTY}/spdlog/lib
        ${THIRDPARTY}/Log/lib
        ${PCL_LIBRARY_DIRS}
    )
    target_compile_definitions(TrackingV3ContractRunner PRIVATE
        _USE_MATH_DEFINES
        AIDITE_SLAM_TRACKING_V3_HAS_PCL=1
    )
    target_link_libraries(TrackingV3ContractRunner PRIVATE
        TrackingV3Fcgf
        ${OpenCV_LIBS}
        TBB::tbb
        OpenMeshCore
        OpenMeshTools
        ${VTK_LIBRARIES}
        ${PCL_LIBRARIES}
        $<IF:$<CONFIG:Debug>,spdlogd,spdlog>
        $<IF:$<CONFIG:Debug>,Log_d,Log>
    )

    set_target_properties(TrackingV3ContractRunner PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${DIST_BIN_DIR}
        DEBUG_POSTFIX "d"
    )
    copy_slam_runtime_dlls(TrackingV3ContractRunner)

    add_executable(SlamInterfacePublicApiContract
        tests/SlamInterfacePublicApiContract.cpp
    )
    target_include_directories(SlamInterfacePublicApiContract PRIVATE
        ${CMAKE_SOURCE_DIR}/src/Interface
        ${OpenCV_INCLUDE_DIRS}
        ${OpenMesh_INCLUDE_DIRS}
        ${THIRDPARTY}/spdlog/include
        ${THIRDPARTY}/Log/include
    )
    target_compile_definitions(SlamInterfacePublicApiContract PRIVATE
        _USE_MATH_DEFINES
    )
    target_link_libraries(SlamInterfacePublicApiContract PRIVATE
        ${PROJECT_NAME}
    )
    set_target_properties(SlamInterfacePublicApiContract PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${DIST_BIN_DIR}
        DEBUG_POSTFIX "d"
    )
    copy_slam_runtime_dlls(SlamInterfacePublicApiContract)
endif()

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
if(SLAM_ENABLE_FCGF)
    install(FILES ${TRACKING_V3_FCGF_RUNTIME_DLLS} DESTINATION bin)
endif()

# ============================================================================
# --- SlamSample Executable Project (Integrated) ---
# ============================================================================

# --- Find SlamSample Source Files ---
file(GLOB_RECURSE SLAMSAMPLE_SOURCES CONFIGURE_DEPENDS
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
    add_executable(SlamSample ${SLAMSAMPLE_SOURCES} ${TRACKING_V3_REVISIT_DIAGNOSTIC_SOURCES})

    # --- SlamSample Include Directories ---
    # ONLY include the public API header from dist/include
    # DO NOT include any internal Slam headers
    target_include_directories(SlamSample PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/src/DataStructures
        ${CMAKE_CURRENT_SOURCE_DIR}/src/Fusion
        ${CMAKE_CURRENT_SOURCE_DIR}/src/Interface
        ${CMAKE_CURRENT_SOURCE_DIR}/src/Octree
        ${CMAKE_CURRENT_SOURCE_DIR}/src/Parameters
        ${CMAKE_CURRENT_SOURCE_DIR}/src/Parameters/Camera
        ${CMAKE_CURRENT_SOURCE_DIR}/src/Parameters/Fusion
        ${CMAKE_CURRENT_SOURCE_DIR}/src/Utils
        ${DIST_INCLUDE_DIR}
        ${OpenCV_INCLUDE_DIRS}
        ${TBB_INCLUDE_DIRS}
        ${OpenMesh_INCLUDE_DIRS}
        ${VTK_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS}
        ${THIRDPARTY}/spdlog/include
        ${THIRDPARTY}/Log/include
        ${GTEST_INCLUDE_DIRS}
    )

    # --- SlamSample Link Directories ---
    target_link_directories(SlamSample PRIVATE
        ${DIST_LIB_DIR}
        ${THIRDPARTY}/spdlog/lib
        ${THIRDPARTY}/Log/lib
        ${PCL_LIBRARY_DIRS}
    )

    # --- SlamSample Link Libraries ---
    target_link_libraries(SlamSample PRIVATE
        TrackingV3Fcgf
        ${PROJECT_NAME}    # Link to Slam library
        ${OpenCV_LIBS}     # Link to OpenCV libraries
        TBB::tbb
        ${VTK_LIBRARIES}   # Link to VTK libraries for visualization
        ${PCL_LIBRARIES}
        GTest::gtest
        GTest::gtest_main
        $<IF:$<CONFIG:Debug>,spdlogd,spdlog>
        $<IF:$<CONFIG:Debug>,Log_d,Log>
    )
    if(WIN32)
        target_link_libraries(SlamSample PRIVATE bcrypt)
    endif()
    if(SLAM_ENABLE_CUDA)
        target_link_libraries(SlamSample PRIVATE CUDA::cudart TrackingV3CudaKernels)
        target_compile_definitions(SlamSample PRIVATE
            AIDITE_SLAM_TRACKING_V3_WITH_CUDA=1
        )
    endif()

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
        AIDITE_SLAM_TRACKING_V3_HAS_PCL=1
        AIDITE_SLAM_SAMPLE_SELECTION_REPLAY=1
        _CONSOLE
    )

    if(DEFINED TRACKING_V3_CONTRACT_SOURCES)
        target_sources(SlamSample PRIVATE ${TRACKING_V3_CONTRACT_SOURCES})
    endif()

    # --- SlamSample Dependency ---
    add_dependencies(SlamSample ${PROJECT_NAME})

    add_custom_command(TARGET SlamSample POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/SlamSample/algCfg_slam.json"
            "$<TARGET_FILE_DIR:SlamSample>/algCfg_slam.json"
        COMMENT "Copying SlamSample algCfg_slam.json to output directory"
    )
    copy_slam_runtime_dlls(SlamSample)

    # --- Visual Studio Folder Organization ---
    source_group("" FILES ${SLAMSAMPLE_SOURCES})

    message(STATUS "SlamSample executable configuration:")
    message(STATUS " - Include dirs: ${DIST_INCLUDE_DIR}")
    message(STATUS " - Link dirs: ${DIST_LIB_DIR}")
    message(STATUS " - Output: ${DIST_BIN_DIR}")
    message(STATUS " - Accessible headers: SlamInterface.h plus internal TrackingV3 smoke headers")
endif()

if(BUILD_SLAM_VIEWER)
    add_subdirectory(apps/SlamViewer)
endif()
