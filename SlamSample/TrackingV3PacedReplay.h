#pragma once

#include "SlamInterface.h"

#include <string>

int RunTrackingV3PacedReplay(const std::string& path, int first, int last,
                            const std::string& jsonConfig, cv::Mat& cameraQ,
                            int periodMs, int finishTimeoutMs,
                            mastercontrol::MeshData* finalMesh,
                            mastercontrol::MeshData* accumulatedChunks,
                            mastercontrol::MeshData* resyncChunks,
                            int slowCallbackMs = 0, int pauseOnLastFrameMs = 0);
