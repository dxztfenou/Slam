#include "TrackingV3/Runner/TrackingV3ContractRunnerCli.h"

#include "TrackingV3/Runner/TrackingV3ContractRunner.h"

#include <cstdlib>
#include <ostream>
#include <string>
#include <vector>

namespace aidite::slam::tracking_v3 {

namespace {

bool parseInt(const char* value, int& parsed) noexcept
{
    if (value == nullptr) {
        return false;
    }

    char* end = nullptr;
    const long number = std::strtol(value, &end, 10);
    if (end == value || *end != '\0') {
        return false;
    }

    parsed = static_cast<int>(number);
    return true;
}

bool parseInt64(const char* value, int64_t& parsed) noexcept
{
    if (value == nullptr) {
        return false;
    }

    char* end = nullptr;
    const long long number = std::strtoll(value, &end, 10);
    if (end == value || *end != '\0') {
        return false;
    }

    parsed = static_cast<int64_t>(number);
    return true;
}

bool parseOptimizationMode(const std::string& value, OptimizationMode& mode) noexcept
{
    if (value == "00") {
        mode = OptimizationMode::Mode00;
        return true;
    }
    if (value == "01") {
        mode = OptimizationMode::Mode01;
        return true;
    }
    if (value == "10") {
        mode = OptimizationMode::Mode10;
        return true;
    }
    if (value == "11") {
        mode = OptimizationMode::Mode11;
        return true;
    }
    return false;
}

const char* modeText(OptimizationMode mode) noexcept
{
    switch (mode) {
    case OptimizationMode::Mode00:
        return "00";
    case OptimizationMode::Mode01:
        return "01";
    case OptimizationMode::Mode10:
        return "10";
    case OptimizationMode::Mode11:
        return "11";
    }
    return "00";
}

bool nextArg(int index, int argc, const char* const* argv, const char*& value) noexcept
{
    if (index + 1 >= argc) {
        value = nullptr;
        return false;
    }
    value = argv[index + 1];
    return value != nullptr;
}

void printUsage(std::ostream& out)
{
    out << "Usage: TrackingV3ContractRunner [--frame-id N] [--timestamp-ns N] "
        << "[--width N] [--height N] [--frames N] [--mode 00|01|10|11]\n"
        << "Runs a synthetic Tracking V3 contract sequence; default --frames is 20. No real scan data or legacy algorithms.\n";
}

} // namespace

int runTrackingV3ContractRunnerCli(int argc, const char* const* argv, std::ostream& out, std::ostream& err)
{
    TrackingV3ContractFrameSpec frame;
    frame.frameId = 86;
    frame.timestampNs = 86000000;
    frame.width = 16;
    frame.height = 12;
    int frameCount = 20;
    OptimizationMode mode = OptimizationMode::Mode00;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i] == nullptr ? std::string{} : std::string(argv[i]);
        const char* value = nullptr;

        if (arg == "--help" || arg == "-h") {
            printUsage(out);
            return 0;
        }
        if (arg == "--frame-id") {
            if (!nextArg(i, argc, argv, value) || !parseInt(value, frame.frameId)) {
                err << "Invalid --frame-id\n";
                return 2;
            }
            ++i;
            continue;
        }
        if (arg == "--timestamp-ns") {
            if (!nextArg(i, argc, argv, value) || !parseInt64(value, frame.timestampNs)) {
                err << "Invalid --timestamp-ns\n";
                return 2;
            }
            ++i;
            continue;
        }
        if (arg == "--width") {
            if (!nextArg(i, argc, argv, value) || !parseInt(value, frame.width)) {
                err << "Invalid --width\n";
                return 2;
            }
            ++i;
            continue;
        }
        if (arg == "--height") {
            if (!nextArg(i, argc, argv, value) || !parseInt(value, frame.height)) {
                err << "Invalid --height\n";
                return 2;
            }
            ++i;
            continue;
        }
        if (arg == "--frames") {
            if (!nextArg(i, argc, argv, value) || !parseInt(value, frameCount) || frameCount <= 0) {
                err << "Invalid --frames\n";
                return 2;
            }
            ++i;
            continue;
        }
        if (arg == "--mode") {
            if (!nextArg(i, argc, argv, value) || !parseOptimizationMode(value, mode)) {
                err << "Invalid --mode; expected 00, 01, 10, or 11\n";
                return 2;
            }
            ++i;
            continue;
        }

        err << "Unknown argument: " << arg << "\n";
        return 2;
    }

    ComputeContext context;
    TrackingV3ContractRunner runner(mode);
    std::vector<TrackingV3ContractFrameSpec> sequence;
    sequence.reserve(static_cast<std::size_t>(frameCount));
    for (int i = 0; i < frameCount; ++i) {
        TrackingV3ContractFrameSpec nextFrame = frame;
        nextFrame.frameId += i;
        nextFrame.timestampNs += static_cast<int64_t>(i) * 1000000LL;
        sequence.push_back(nextFrame);
    }
    const auto result = runner.runSequence(sequence, context);
    const auto& summary = result.value;
    const auto sourceDiagnostics = frameSourceDiagnosticValues(summary.sourceDiagnostics);

    out << "TrackingV3ContractRunner "
        << "frameId=" << summary.frameId
        << " mode=" << modeText(summary.optimizationMode)
        << " initStatus=" << static_cast<int>(summary.initStatus)
        << " startStatus=" << static_cast<int>(summary.startStatus)
        << " frameStatus=" << static_cast<int>(summary.frameStatus)
        << " stopStatus=" << static_cast<int>(summary.stopStatus)
        << " completed=" << (summary.frameCompleted ? "true" : "false")
        << " processedFrames=" << summary.processedFrameCount
        << " lastFrameId=" << summary.lastFrameId
        << " historySize=" << summary.historySize
        << ' ' << sourceDiagnostics[0].name << '=' << sourceDiagnostics[0].value
        << ' ' << sourceDiagnostics[1].name << '=' << sourceDiagnostics[1].value
        << ' ' << sourceDiagnostics[2].name << '=' << sourceDiagnostics[2].value
        << ' ' << sourceDiagnostics[3].name << '=' << sourceDiagnostics[3].value
        << ' ' << sourceDiagnostics[4].name << '=' << sourceDiagnostics[4].value
        << ' ' << sourceDiagnostics[5].name << '=' << sourceDiagnostics[5].value
        << ' ' << sourceDiagnostics[6].name << '=' << sourceDiagnostics[6].value
        << " events=" << summary.schedulerEventCount
        << " trackingRiskEvents=" << summary.trackingRiskEventCount
        << " acceptedEvents=" << summary.frameAcceptedEventCount
        << " stopEvents=" << summary.stopEventCount
        << " frameSummaries=" << summary.frameSummaryCount
        << " sourceSummaries=" << summary.frameSourceSummaryCount
        << " publishes=" << summary.publishCount
        << " realData=false"
        << " legacyAlgorithm=false"
        << "\n";

    if (!result) {
        err << result.error.module << ": " << result.error.reason << "\n";
        return 1;
    }

    return 0;
}

} // namespace aidite::slam::tracking_v3
