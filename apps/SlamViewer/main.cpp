#include "OptimizationWaveAnimator.h"
#include "ReplaySession.h"

#include "Log.h"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cstdio>
#include <cstring>
#include <fstream>
#include "ReplayCameraConfig.h"
#include <future>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string_view>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif

namespace slam_viewer {
namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using FrameEvent = mastercontrol::FramePointCloudEvent;
using OptimizationEvent = mastercontrol::OptimizationVisualEvent;
using V3 = Eigen::Vector3f;
using M4 = Eigen::Matrix4f;
constexpr auto accent = ImVec4(0.33f,0.88f,0.82f,1.0f);
constexpr auto muted = ImVec4(0.64f,0.71f,0.78f,1.0f);
constexpr auto warm = ImVec4(1.0f,0.75f,0.40f,1.0f);

struct TriggerStyle { const char* reason; const char* code; ImVec4 color; };
constexpr std::array<TriggerStyle,6> triggers{{
    {"LoopClosureAuto", "T1", accent},
    {"PostRelocStitch", "T2", warm},
    {"DriftBudgetProbe", "T3", {0.56f,0.74f,1.0f,1.0f}},
    {"IdleOpportunistic", "T4", {0.80f,0.68f,0.99f,1.0f}},
    {"BatchEnd", "T6", {0.68f,0.89f,0.64f,1.0f}},
    {"Other", "?", muted},
}};
constexpr std::size_t batchEndTrigger = 4;

std::size_t triggerIndex(std::string_view reason)
{
    const auto match = std::find_if(triggers.begin(), triggers.end(),
        [&](const auto& style) { return style.reason == reason; });
    return match == triggers.end() ? triggers.size() - 1 : static_cast<std::size_t>(match - triggers.begin());
}

V3 transform(const M4& m, const V3& p)
{
    return m.topLeftCorner<3,3>() * p + m.topRightCorner<3,1>();
}

struct Frame {
    PointBlock points;
    int source = -1;
    bool recovery = false;
};
struct TimelineEntry {
    OptimizationEvent event;
    double seconds = 0.0;
};

struct Scene {
    PointCloudSceneRenderer renderer;
    std::vector<Frame> frames;
    std::vector<FrameGpuState> displayed;
    std::vector<M4> target;
    std::vector<TimelineEntry> timeline;
    std::array<int,triggers.size()> triggerCounts{};
    OptimizationWaveAnimator::SlotMap ordinals;
    std::unordered_map<int,std::size_t> sources;
    OptimizationWaveAnimator wave;
    std::uint64_t epoch = 0, version = 0, lastOrdinal = 0;
    int highlighted = -1, online = 0, rejectedEvents = 0;

    void reset()
    {
        renderer.clear();
        frames.clear();
        displayed.clear();
        target.clear();
        timeline.clear();
        triggerCounts.fill(0);
        ordinals.clear();
        sources.clear();
        wave = {};
        epoch = version = lastOrdinal = 0;
        highlighted = -1;
        online = rejectedEvents = 0;
    }

    void add(const FrameEvent& frame)
    {
        if (frame.sessionEpoch < epoch) return;
        if (frame.sessionEpoch > epoch) {
            reset();
            epoch = frame.sessionEpoch;
        }
        if (frame.globalVersion != version || frame.commitOrdinal <= lastOrdinal || frames.size() >= maxFrames) {
            ++rejectedEvents;
            return;
        }
        lastOrdinal = frame.commitOrdinal;
        const auto i = frames.size();
        FrameGpuState gpu;
        gpu.pose = frame.worldPose;
        gpu.appearance.w() = frame.isRecoveryFrame ? 1.0f : 0.0f;
        frames.push_back({renderer.append(frame, static_cast<std::uint32_t>(i)), frame.frameId, frame.isRecoveryFrame});
        displayed.push_back(gpu);
        target.push_back(frame.worldPose);
        ordinals.emplace(frame.commitOrdinal, i);
        sources.try_emplace(frame.frameId, i);
    }

    void update(OptimizationEvent event, double seconds, OptimizationWaveAnimator::Order order, bool animate)
    {
        if (event.sessionEpoch < epoch) return;
        if (event.sessionEpoch != epoch || event.oldGlobalVersion != version ||
            event.newGlobalVersion != version + 1) {
            ++rejectedEvents;
            return;
        }
        version = event.newGlobalVersion;
        const auto kind = triggerIndex(event.triggerReason);
        ++triggerCounts[kind];
        if (kind < batchEndTrigger) ++online;
        wave.start(event, ordinals, displayed, target, false, order, animate);
        LogInfo("SLAM_VIEWER_EVENT t={:.3f} kind={} version={} cursor={} constraints={} preMm={:.6f} postMm={:.6f} solverMs={:.3f} frames={}",
            seconds, event.triggerReason, version, event.snapshotCommitOrdinal, event.loopEdges.size(),
            event.preMaxSurfaceErrMm, event.postMaxSurfaceErrMm, event.solverTimeMs, displayed.size());
        timeline.push_back({std::move(event), seconds});
        highlighted = static_cast<int>(timeline.size()) - 1;
    }

    void play(int index, OptimizationWaveAnimator::Order order, bool animate)
    {
        if (index < 0 || index >= static_cast<int>(timeline.size())) return;
        highlighted = index;
        wave.start(timeline[index].event, ordinals, displayed, target, true, order, animate);
    }
};

struct Orbit {
    V3 center = {0,0,150};
    float yaw = -0.16f, pitch = 0.22f, distance = 135.0f;
    bool autoFit = true, follow = false;

    void fit(const Scene& scene, float ease)
    {
        if (scene.frames.empty()) return;
        V3 min = V3::Constant(1.e30f), max = V3::Constant(-1.e30f);
        // A spatial sample is enough for camera framing; never read the VBO back.
        const std::size_t frameStep = std::max<std::size_t>(1, scene.frames.size()/48);
        for (std::size_t i = 0; i < scene.frames.size(); i += frameStep) {
            const auto& points = *scene.frames[i].points;
            const auto pointStep = std::max<std::size_t>(1, points.size()/40);
            for (std::size_t j = 0; j < points.size(); j += pointStep) {
                const auto& p = points[j];
                const V3 world = transform(scene.target[i], {p.x,p.y,p.z});
                min = min.cwiseMin(world);
                max = max.cwiseMax(world);
            }
        }
        if (min.x() > max.x()) return;
        center += ease * (0.5f*(min+max) - center);
        distance += ease * (std::max(22.0f, (max-min).norm() * 1.45f) - distance);
    }

    M4 matrix() const
    {
        const V3 direction(std::sin(yaw)*std::cos(pitch), -std::sin(pitch), -std::cos(yaw)*std::cos(pitch));
        const V3 eye = center + distance * direction;
        const V3 right = V3(0,-1,0).cross(direction).normalized();
        const V3 up = direction.cross(right);
        M4 m = M4::Identity();
        m.block<1,3>(0,0) = right.transpose();
        m.block<1,3>(1,0) = up.transpose();
        m.block<1,3>(2,0) = direction.transpose();
        m.topRightCorner<3,1>() = -m.topLeftCorner<3,3>() * eye;
        return m;
    }
};

M4 perspective(float aspect, float nearPlane, float farPlane)
{
    const float f = 1.0f / std::tan(0.39f);
    M4 p = M4::Zero();
    p(0,0) = f/aspect; p(1,1) = f;
    p(2,2) = -(farPlane+nearPlane)/(farPlane-nearPlane);
    p(2,3) = -2*farPlane*nearPlane/(farPlane-nearPlane);
    p(3,2) = -1;
    return p;
}

void addLine(std::vector<SceneLineVertex>& out, const V3& a, const V3& b, ImVec4 color)
{
    for (const auto& p : {a,b}) out.push_back({p.x(),p.y(),p.z(),color.x,color.y,color.z,color.w});
}

void drawGuides(std::vector<SceneLineVertex>& out, const Scene& scene, bool trajectory,
                bool camera, bool arcs, bool reduced)
{
    out.clear();
    if (scene.displayed.empty()) return;
    const auto& states = scene.displayed;
    if (trajectory) {
        for (std::size_t i = 1; i < states.size(); ++i) {
            auto c = scene.frames[i].recovery ? warm : accent;
            c.w = 0.40f;
            addLine(out, states[i-1].pose.topRightCorner<3,1>(), states[i].pose.topRightCorner<3,1>(), c);
        }
    }
    if (camera) {
        const auto& pose = states.back().pose;
        const V3 origin = pose.topRightCorner<3,1>();
        const std::array<V3,4> corners{V3(-4,-3,9), V3(4,-3,9), V3(4,3,9), V3(-4,3,9)};
        for (unsigned i = 0; i < corners.size(); ++i) {
            addLine(out, origin, transform(pose,corners[i]), accent);
            addLine(out, transform(pose,corners[i]), transform(pose,corners[(i+1U)%4U]), accent);
        }
    }
    if (!arcs || scene.highlighted < 0) return;
    const auto& event = scene.timeline[scene.highlighted].event;
    const auto endpoint = [&](const V3& world, int id) -> V3 {
        const auto slot = scene.sources.find(id);
        if (slot == scene.sources.end()) return world;
        const auto update = std::find_if(event.frameUpdates.begin(),event.frameUpdates.end(),
            [id](const auto& item) { return item.frameId == id; });
        if (update == event.frameUpdates.end()) return world;
        const auto& final = update->newPose;
        const V3 p = final.topLeftCorner<3,3>().transpose() * (world - final.topRightCorner<3,1>());
        return transform(states[slot->second].pose,p);
    };
    for (const auto& edge : event.loopEdges) {
        const V3 a = endpoint(edge.anchorCentroidWorld,edge.anchorFrameId);
        const V3 b = endpoint(edge.currentCentroidWorld,edge.currentFrameId);
        const V3 mid = (a + b)*0.5f + V3(0.35f,-1,-0.45f)*std::clamp(7.0f+(b-a).norm()*0.28f,7.0f,20.0f);
        V3 last = a;
        const float wavefront = scene.wave.progress();
        for (int i = 1; i <= 24; ++i) {
            const float t = i/24.0f;
            const V3 p = (1-t)*(1-t)*a + 2.0f*t*(1-t)*mid + t*t*b;
            auto c = warm;
            c.w = reduced || !scene.wave.active() ? 0.32f :
                0.65f + 0.35f*std::exp(-20.0f*(t-wavefront)*(t-wavefront));
            addLine(out,last,p,c);
            if (!reduced && scene.wave.active()) {
                auto halo = c;
                halo.w *= 0.28f;
                const V3 offset{0.19f,0.10f,0.05f};
                addLine(out,last+offset,p+offset,halo);
                addLine(out,last-offset,p-offset,halo);
            }
            last = p;
        }
    }
}

std::string exportPly(const fs::path& path, const std::vector<Frame>& frames, const std::vector<FrameGpuState>& pose)
{
    try {
        std::size_t count = 0;
        for (const auto& frame : frames) count += frame.points->size();
        std::ofstream file(path, std::ios::binary);
        file << "ply\nformat binary_little_endian 1.0\ncomment SlamViewer displayed points, millimetres\n"
             << "element vertex " << count << "\nproperty float x\nproperty float y\nproperty float z\n"
             << "property float nx\nproperty float ny\nproperty float nz\n"
             << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
        std::vector<char> bytes;
        for (std::size_t i = 0; i < frames.size(); ++i) {
            const auto& points = *frames[i].points;
            const auto& m = pose[i].pose;
            constexpr std::size_t vertexBytes = 6U*sizeof(float) + 3U;
            bytes.resize(points.size()*vertexBytes);
            auto* dst = bytes.data();
            for (const auto& p : points) {
                const V3 xyz = transform(m, {p.x,p.y,p.z});
                V3 n = V3::Zero();
                for (int j = 0; j < 3; ++j) {
                    const int u = (p.normal >> (8*j)) & 255U;
                    n[j] = (u < 128 ? u : u-256)/127.0f;
                }
                n = m.topLeftCorner<3,3>() * n;
                const float v[] = {xyz.x(),xyz.y(),xyz.z(),n.x(),n.y(),n.z()};
                std::memcpy(dst,v,sizeof(v));
                for (int j = 0; j < 3; ++j) dst[sizeof(v)+j] = static_cast<char>(p.color >> (8*j));
                dst += vertexBytes;
            }
            file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        }
        file.close();
        return file ? "Saved " + path.string() : "PLY write failed: " + path.string();
    } catch (const std::exception& e) { return e.what(); }
}

struct Metrics {
    std::vector<double> scan, orbit, gpu;
    double maxGpuBytes = 0;
    bool waveSaved = false, startSaved = false, endSaved = false;

    static double fps(const std::vector<double>& ms)
    {
        const auto total = std::accumulate(ms.begin(),ms.end(),0.0);
        return total > 0.0 ? 1000.0*ms.size()/total : 0.0;
    }
    static double p99(std::vector<double> ms)
    {
        std::sort(ms.begin(), ms.end());
        return ms.empty() ? 0 : ms[static_cast<std::size_t>(std::ceil(ms.size()*0.99))-1U];
    }
    void write(const fs::path& dir, const ReplayStatus& status, const Scene& scene, InputSource source, int w, int h)
    {
        std::ofstream file(dir / "viewer-summary.txt");
        file << std::fixed << std::setprecision(3)
             << "viewport_px=" << w << 'x' << h
             << "\nsource=" << (source == InputSource::SimulatedLive ? "live-simulated" : "directory")
             << "\nsubmitted=" << status.submitted
             << "\naccepted=" << status.accepted << "\npoint_frames=" << scene.frames.size()
             << "\npoints=" << scene.renderer.pointCount() << "\nonline_events=" << scene.online
             << "\nversions=" << scene.version << "\nrejected_events=" << scene.rejectedEvents
             << "\ntracking_return_hz=" << status.returnHz << "\ntracking_p99_ms=" << status.inputP99Ms
             << "\nscan_fps=" << fps(scan) << "\nscan_p99_ms=" << p99(scan)
             << "\norbit_fps=" << fps(orbit) << "\norbit_p99_ms=" << p99(orbit)
             << "\norbit_gpu_p99_ms=" << p99(gpu) << "\npeak_allocated_gl_mib=" << maxGpuBytes / 1048576.0
             << "\nwave_capture=" << (waveSaved ? "yes" : "no") << '\n';
        for (std::size_t i = 0; i < triggers.size(); ++i) {
            file << "events_" << triggers[i].reason << '=' << scene.triggerCounts[i] << '\n';
        }
        for (const auto& row : scene.timeline) {
            const auto& e = row.event;
            file << "v" << e.newGlobalVersion << ' ' << e.triggerReason << " t=" << row.seconds
                 << " edges=" << e.loopEdges.size() << " pre=" << e.preMaxSurfaceErrMm
                 << " post=" << e.postMaxSurfaceErrMm << " solve_ms=" << e.solverTimeMs << '\n';
        }
        if (!file) throw std::runtime_error("Could not write the viewer measurement.");
        std::ofstream poses(dir / "versioned-poses.csv");
        poses << "version,frame,tx,ty,tz,qx,qy,qz,qw\n" << std::setprecision(9);
        for (const auto& row : scene.timeline) {
            for (const auto& update : row.event.frameUpdates) {
                const auto t = update.newPose.topRightCorner<3,1>();
                const Eigen::Quaternionf q(update.newPose.topLeftCorner<3,3>());
                poses << row.event.newGlobalVersion << ',' << update.frameId << ','
                      << t.x() << ',' << t.y() << ',' << t.z() << ','
                      << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << '\n';
            }
        }
        if (!poses) throw std::runtime_error("Could not write the versioned poses.");
    }
};

void capture(const fs::path& path, int width, int height)
{
    cv::Mat image(height, width, CV_8UC3);
    glReadBuffer(GL_BACK);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0,0,width,height,GL_BGR,GL_UNSIGNED_BYTE,image.data);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    cv::flip(image,image,0);
    if (!cv::imwrite(path.string(),image)) throw std::runtime_error("PNG capture failed: " + path.string());
}

const char* name(ReplayStatus::Stage stage)
{
    using Stage = ReplayStatus::Stage;
    switch (stage) {
    case Stage::Loading: return "Preparing";
    case Stage::Running: return "Scanning";
    case Stage::Finalizing: return "Finalizing";
    case Stage::Done: return "Complete";
    case Stage::Error: return "Error";
    }
    return "";
}

void positionPanel(const char* title, float x, float y, float w, float h, bool scroll = false)
{
    ImGui::SetNextWindowPos({x,y});
    ImGui::SetNextWindowSize({w,h});
    const auto decoration = scroll ? ImGuiWindowFlags_NoDecoration & ~ImGuiWindowFlags_NoScrollbar : ImGuiWindowFlags_NoDecoration;
    ImGui::Begin(title, nullptr, decoration | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
}

struct Viewport { float x, y, w, h; };
bool inViewport(Viewport r, ImVec2 p)
{
    return p.x >= r.x && p.y >= r.y && p.x < r.x+r.w && p.y < r.y+r.h;
}

void trackOrbit(Orbit& orbit, const Scene& scene, Viewport view, float dt)
{
    const auto& io = ImGui::GetIO();
    const bool input = !io.WantCaptureMouse && inViewport(view,io.MousePos);
    if (input && (ImGui::IsMouseDragging(ImGuiMouseButton_Left) || ImGui::IsMouseDragging(ImGuiMouseButton_Right))) {
        orbit.autoFit = orbit.follow = false;
        if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            orbit.yaw -= 0.007f * io.MouseDelta.x;
            orbit.pitch = std::clamp(orbit.pitch + 0.007f*io.MouseDelta.y, -1.5f, 1.5f);
        } else {
            const M4 m = orbit.matrix();
            orbit.center += orbit.distance * 0.0014f *
                (-io.MouseDelta.x*m.block<1,3>(0,0).transpose() + io.MouseDelta.y*m.block<1,3>(1,0).transpose());
        }
    }
    if (orbit.autoFit) orbit.fit(scene,std::min(dt*4.0f,1.0f));
    if (orbit.follow && !scene.frames.empty() && !scene.frames.back().points->empty()) {
        const auto& p = (*scene.frames.back().points)[scene.frames.back().points->size()/2];
        orbit.center += std::min(dt*3.0f,1.0f)*(transform(scene.displayed.back().pose,{p.x,p.y,p.z})-orbit.center);
    }
    if (input && io.MouseWheel != 0) {
        orbit.autoFit = false;
        orbit.distance = std::clamp(orbit.distance*std::exp(-0.14f*io.MouseWheel),5.0f,1200.0f);
    }
}

int app(GLFWwindow* window, const ReplayOptions& options, const fs::path& record,
        int recordOnlineFrame)
{
    Scene scene;
    Orbit orbit;
    Metrics metrics;
    RenderOptions render;
    std::unique_ptr<ReplaySession> replay;
    std::deque<SceneEvent> pending;
    std::vector<SceneLineVertex> lines;
    std::future<std::string> exporting;
    std::string notice;
    bool trajectory = false, camera = false, arcs = true, reduced = false, slow = false;
    int order = 1, delay = options.delayMs, selected = -1;
    int sourceChoice = options.source == InputSource::SimulatedLive ? 1 : 0;
    auto activeSource = options.source;
    float speed = 1.0f, waveSpeed = 1.0f;
    auto started = Clock::now(), previous = started;
    double orbitSeconds = -1.0;
    bool launched = false;
    bool onlineOrbitSaved = false;
    const auto inputDelay = [&] {
        return std::max(activeSource == InputSource::SimulatedLive ? 1 : 0, static_cast<int>(delay/speed));
    };
    auto start = [&] {
        if (options.directory.empty()) return;
        if (replay) replay.reset();
        scene.reset();
        pending.clear();
        metrics = {};
        orbit = {};
        selected = -1;
        started = Clock::now();
        ReplayOptions next = options;
        activeSource = sourceChoice == 1 ? InputSource::SimulatedLive : InputSource::Directory;
        if (activeSource == InputSource::SimulatedLive && delay == 0) delay = 40;
        next.source = activeSource;
        next.delayMs = inputDelay();
        replay = std::make_unique<ReplaySession>(std::move(next));
        launched = true;
    };
    start();

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        const auto now = Clock::now();
        const auto dt = std::chrono::duration<double>(now-previous).count();
        previous = now;
        const float visualDt = static_cast<float>(std::min(dt,0.25));
        const auto status = replay ? replay->status() : ReplayStatus{};
        using Stage = ReplayStatus::Stage;
        if (!record.empty() && status.stage == Stage::Error) throw std::runtime_error(status.message);
        scene.wave.advance(reduced ? 2.0f : visualDt * waveSpeed, scene.displayed, scene.target);
        const auto waveOrder = order == 0 ? OptimizationWaveAnimator::Order::Frame : OptimizationWaveAnimator::Order::Topology;
        if (replay && pending.empty()) pending = replay->takeEvents();
        const auto consumeUntil = Clock::now() + std::chrono::milliseconds(3);
        bool captureOnline = false;
        while (!pending.empty() && Clock::now() < consumeUntil) {
            if (auto* frame = std::get_if<FrameEvent>(&pending.front())) {
                scene.add(*frame);
            } else {
                const auto& event = std::get<OptimizationEvent>(pending.front());
                if (recordOnlineFrame >= 0 && !onlineOrbitSaved && !scene.frames.empty() &&
                    triggerIndex(event.triggerReason) == batchEndTrigger) {
                    captureOnline = true;
                    break;
                }
                scene.update(std::get<OptimizationEvent>(std::move(pending.front())),
                    std::chrono::duration<double>(now-started).count(),waveOrder,!reduced);
                selected = scene.highlighted;
            }
            pending.pop_front();
            if (recordOnlineFrame >= 0 && !onlineOrbitSaved && !scene.frames.empty() &&
                scene.frames.back().source >= recordOnlineFrame) {
                captureOnline = true;
                break;
            }
        }
        if (exporting.valid() && exporting.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            notice = exporting.get();
        }

        int fbw=0, fbh=0;
        glfwGetFramebufferSize(window,&fbw,&fbh);
        if (fbw == 0 || fbh == 0) {
            glfwWaitEventsTimeout(0.05);
            continue;
        }
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        const auto& io = ImGui::GetIO();
        const float w = io.DisplaySize.x, h = io.DisplaySize.y;
        const float top = 53.0f, side = std::clamp(w*0.23f,260.0f,328.0f);
        const float bottom = 134.0f;
        const Viewport view{0,top,w-side,h-top-bottom};
        trackOrbit(orbit,scene,view,visualDt);

        positionPanel("Session status",0,0,w,top);
        ImGui::TextColored(accent,"SLAM VIEWER");
        ImGui::SameLine(146);
        ImGui::TextColored(muted,activeSource == InputSource::SimulatedLive ? "V4 / SIMULATED LIVE" : "V4 / POINT CLOUD REPLAY");
        if (launched && w > 785) {
            ImGui::SameLine(390);
            ImGui::TextColored(status.stage == Stage::Error || (status.submitted && !status.tracking) ? warm : accent,
                "%s", status.stage == Stage::Running ?
                (status.paused ? "Paused" : (status.tracking ? "Tracking" : (status.submitted ? "Lost" : "Starting"))) :
                name(status.stage));
            ImGui::SameLine(500);
            ImGui::Text("%d point frames  /  v%llu   |   %.1f Hz input   %.0f FPS view",
                static_cast<int>(scene.frames.size()), static_cast<unsigned long long>(scene.version),
                status.returnHz,io.Framerate);
        }
        ImGui::End();

        positionPanel("Controls",w-side,top,side,h-top,true);
        ImGui::PushItemWidth(-106.0f);
        ImGui::TextColored(accent,"DATA SOURCE");
        if (options.directory.empty()) {
            ImGui::TextWrapped("Start SlamViewer with a numbered scan folder and the JSON configuration. Use --help for an example.");
        } else {
            ImGui::TextWrapped("%s",options.directory.filename().string().c_str());
            const char* sources[] = {"Directory replay", "Simulated live"};
            ImGui::Combo("Source", &sourceChoice, sources, 2);
            const bool changedSource = (sourceChoice == 1) != (activeSource == InputSource::SimulatedLive);
            if (changedSource) ImGui::TextColored(warm,"Source changes on the next run.");
            ImGui::Text("%d - %d   /   Source %d",options.first,options.last,status.source);
            ImGui::ProgressBar(static_cast<float>(status.submitted)/(options.last-options.first+1),ImVec2(-1,5),"");
            ImGui::BeginDisabled(status.stage != Stage::Running);
            if (ImGui::Button(status.paused ? "Resume" : "Pause",ImVec2(91,30))) replay->togglePause();
            ImGui::SameLine();
            if (ImGui::Button("Step",ImVec2(65,30))) replay->step();
            ImGui::SameLine();
            if (ImGui::Button("Finish",ImVec2(66,30))) replay->finishInput();
            ImGui::EndDisabled();
            ImGui::BeginDisabled(status.stage != Stage::Done && status.stage != Stage::Error);
            if (ImGui::Button("Start next run",ImVec2(-1,28))) start();
            ImGui::EndDisabled();
            bool changed = false;
            if (activeSource == InputSource::SimulatedLive) {
                changed = ImGui::SliderInt("Period (ms)",&delay,1,250);
            } else {
                const char* cadence[] = {"No wait", "Serial 40 ms", "Custom interval"};
                int cadenceIndex = delay == 0 ? 0 : (delay == 40 ? 1 : 2);
                changed = ImGui::Combo("Cadence",&cadenceIndex,cadence,3);
                if (changed) delay = cadenceIndex == 0 ? 0 : (cadenceIndex == 1 ? 40 : 80);
                if (cadenceIndex == 2) changed |= ImGui::SliderInt("Wait (ms)",&delay,1,250);
            }
            if (delay != 0) changed |= ImGui::SliderFloat("Feed speed",&speed,0.25f,4.0f,"%.2fx");
            if (changed && replay) replay->setDelay(inputDelay());
        }
        if (!status.message.empty()) ImGui::TextWrapped("%s",status.message.c_str());
        ImGui::Spacing();
        ImGui::SeparatorText("Optimization events");
        for (std::size_t i = 0; i <= batchEndTrigger; ++i) {
            const auto& style = triggers[i];
            ImGui::TextColored(scene.triggerCounts[i] ? style.color : muted,
                "%s  %s  %d",style.code,style.reason,scene.triggerCounts[i]);
        }
        ImGui::SeparatorText("Wave");
        const char* orders[] = {"Frame order","Topology BFS"};
        ImGui::Combo("Order",&order,orders,2);
        if (ImGui::Checkbox("Slow motion (0.25x)",&slow)) waveSpeed = slow ? 0.25f : 1.0f;
        ImGui::Checkbox("Reduce motion",&reduced);
        ImGui::BeginDisabled(scene.timeline.empty());
        if (ImGui::Button("Replay latest wave",ImVec2(-1,29))) {
            selected = static_cast<int>(scene.timeline.size())-1;
            scene.play(selected,waveOrder,!reduced);
        }
        ImGui::EndDisabled();
        if (scene.wave.active()) ImGui::ProgressBar(scene.wave.progress(),ImVec2(-1,5),"");
        ImGui::Spacing();
        ImGui::SeparatorText("Point cloud");
        const char* colors[] = {"Tooth color","Frame colors","Correction heat"};
        ImGui::Combo("Color",&render.colorMode,colors,3);
        ImGui::SliderFloat("Splat size",&render.pointSize,1.4f,4.8f,"%.1f");
        ImGui::Checkbox("Normal ellipses",&render.elliptical);
        ImGui::Checkbox("Eye-dome lighting",&render.edl);
        if (render.edl) ImGui::SliderFloat("EDL strength",&render.edlStrength,0.0f,100.0f,"%.0f");
        ImGui::Checkbox("Trajectory",&trajectory);
        ImGui::SameLine();
        ImGui::Checkbox("Frustum",&camera);
        ImGui::Checkbox("Loop arcs",&arcs);
        if (ImGui::Checkbox("Follow scanner",&orbit.follow) && orbit.follow) orbit.autoFit = false;
        ImGui::SameLine();
        if (ImGui::SmallButton("Fit")) { orbit.follow=false; orbit.autoFit=true; orbit.fit(scene,1.0f); }
        ImGui::Spacing();
        ImGui::TextColored(muted,"%.2f M points  /  %.0f MiB GL",
            scene.renderer.pointCount()/1.e6,scene.renderer.allocatedBytes()/1048576.0);
        ImGui::TextColored(muted,"GPU scene %.1f ms  /  %d auto loops",scene.renderer.gpuMs(),scene.online);
        if (scene.rejectedEvents) ImGui::TextColored(warm,"Version gaps: %d",scene.rejectedEvents);
        ImGui::BeginDisabled(scene.frames.empty() || exporting.valid());
        if (ImGui::Button("Export current PLY",ImVec2(-1,33))) {
            notice = "Writing point cloud...";
            const auto file = fs::current_path() / "SlamViewer.ply";
            exporting = std::async(std::launch::async,exportPly,file,scene.frames,scene.displayed);
        }
        ImGui::EndDisabled();
        if (!notice.empty()) ImGui::TextWrapped("%s",notice.c_str());
        ImGui::PopItemWidth();
        ImGui::End();

        positionPanel("Event timeline",0,h-bottom,w-side,bottom);
        ImGui::TextColored(accent,"OPTIMIZATION TIMELINE");
        ImGui::SameLine();
        ImGui::TextColored(muted,"%d online  /  %d total",scene.online,static_cast<int>(scene.timeline.size()));
        if (scene.timeline.empty()) {
            ImGui::TextColored(muted,"Waiting for a verified loop. Revisit events appear here during replay.");
        } else {
            ImGui::BeginChild("versions",ImVec2(0,49),ImGuiChildFlags_None,ImGuiWindowFlags_HorizontalScrollbar);
            for (int i = 0; i < static_cast<int>(scene.timeline.size()); ++i) {
                if (i) ImGui::SameLine();
                const auto& row = scene.timeline[i];
                char label[48]{};
                const auto& style = triggers[triggerIndex(row.event.triggerReason)];
                std::snprintf(label,sizeof(label),"%s  v%llu  %.1fs",style.code,
                    static_cast<unsigned long long>(row.event.newGlobalVersion),row.seconds);
                ImGui::PushStyleColor(ImGuiCol_Text, style.color);
                if (ImGui::Selectable(label,i==selected,0,ImVec2(125,28))) {
                    selected=i;
                    scene.play(i,waveOrder,!reduced);
                }
                ImGui::PopStyleColor();
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", row.event.triggerReason.c_str());
            }
            ImGui::EndChild();
            if (selected>=0) {
                const auto& e = scene.timeline[selected].event;
                ImGui::TextColored(triggers[triggerIndex(e.triggerReason)].color,
                    "%s   |   %d constraints   |   %.2f ms solve",e.triggerReason.c_str(),
                    static_cast<int>(e.loopEdges.size()),e.solverTimeMs);
                ImGui::TextColored(warm,"Max constraint residual:  %.3f  ->  %.4f mm",e.preMaxSurfaceErrMm,e.postMaxSurfaceErrMm);
            }
        }
        ImGui::End();
        auto* overlay = ImGui::GetForegroundDrawList();
        overlay->AddText(ImVec2(15,top+11),IM_COL32(190,213,226,255),"LIVE POINTS    /    mm");
        overlay->AddText(ImVec2(15,h-bottom-26),IM_COL32(166,190,205,255),"Drag to orbit   /   Right drag to pan   /   Scroll to zoom");
        if (scene.frames.empty()) {
            overlay->AddText(ImVec2(24,top+54),IM_COL32(200,219,231,255),
                launched ? "Waiting for the first committed camera frame..." : "No recording selected");
        }

        const bool orbits = !record.empty() && status.stage == Stage::Done && pending.empty() && !scene.wave.active();
        if (orbits) {
            if (orbitSeconds < 0.0) {
                orbitSeconds = 0.0;
                orbit.fit(scene,1.0f);
                orbit.autoFit = false;
            } else {
                orbitSeconds += dt;
                orbit.yaw += visualDt * 0.46f;
                metrics.orbit.push_back(dt*1000.0);
                metrics.gpu.push_back(scene.renderer.gpuMs());
            }
        }
        if (status.stage == Stage::Running && scene.frames.size() > 5) metrics.scan.push_back(dt*1000.0);
        const int rw = std::max(1,static_cast<int>(view.w*io.DisplayFramebufferScale.x));
        const int rh = std::max(1,static_cast<int>(view.h*io.DisplayFramebufferScale.y));
        const int y = static_cast<int>(bottom*io.DisplayFramebufferScale.y);
        glViewport(0,0,fbw,fbh);
        glClearColor(0.047f,0.071f,0.10f,1);
        glClear(GL_COLOR_BUFFER_BIT);
        drawGuides(lines,scene,trajectory,camera,arcs,reduced);
        auto renderOrbit = orbit;
        if (captureOnline) {
            renderOrbit.fit(scene, 1.0f);
            renderOrbit.yaw = 0.60f;
            renderOrbit.pitch = 0.32f;
        }
        scene.renderer.draw(0,y,rw,rh,renderOrbit.matrix(),perspective(static_cast<float>(rw)/rh,2.0f,2500.0f),
            2.0f,2500.0f,scene.displayed,lines,render);
        metrics.maxGpuBytes = std::max(metrics.maxGpuBytes,static_cast<double>(scene.renderer.allocatedBytes()));
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        if (captureOnline) {
            capture(record / "online-orbit.png", fbw, fbh);
            std::ofstream receipt(record / "online-orbit.txt");
            receipt << "requested_frame=" << recordOnlineFrame
                    << "\nlast_accepted_frame=" << scene.frames.back().source
                    << "\nversion=" << scene.version
                    << "\nbatch_end_events=" << scene.triggerCounts[batchEndTrigger] << '\n';
            std::ofstream poses(record / "online-poses.csv");
            poses << "version,frame,tx,ty,tz,qx,qy,qz,qw\n" << std::setprecision(9);
            for (std::size_t i = 0; i < scene.frames.size(); ++i) {
                const auto t = scene.target[i].topRightCorner<3, 1>();
                const Eigen::Quaternionf q(scene.target[i].topLeftCorner<3, 3>());
                poses << scene.version << ',' << scene.frames[i].source << ','
                      << t.x() << ',' << t.y() << ',' << t.z() << ','
                      << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << '\n';
            }
            onlineOrbitSaved = true;
        }
        if (!record.empty() && scene.online == 1 && scene.wave.active()) {
            const float p = scene.wave.progress();
            if (!metrics.startSaved && p > 0.04f) {
                capture(record / "wave-start.png",fbw,fbh);
                metrics.startSaved = true;
            } else if (!metrics.waveSaved && p > 0.45f) {
                capture(record / "wave.png",fbw,fbh);
                metrics.waveSaved = true;
            } else if (!metrics.endSaved && p > 0.93f) {
                capture(record / "wave-end.png",fbw,fbh);
                metrics.endSaved = true;
            }
        }
        if (orbits && orbitSeconds > 5.0) {
            capture(record / "orbit.png",fbw,fbh);
            metrics.write(record,status,scene,activeSource,rw,rh);
            const auto saved = exportPly(record / "SlamViewer.ply",scene.frames,scene.displayed);
            std::cout << saved << '\n';
            if (saved.rfind("Saved ",0) != 0) return 4;
            return scene.rejectedEvents == 0 ? 0 : 3;
        }
        glfwSwapBuffers(window);
        // 使用主动高分辨率 60 Hz 步调控制代替驱动阻塞式 VSync, 避免混显笔记本在 DWM 节能或 CUDA 并发时被拖入 4-7 FPS 阻塞.
        static const auto paceFrame = []() {
            const auto period = std::chrono::microseconds(16667);
#ifdef _WIN32
            struct HighResTimer {
                HANDLE handle = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
                ~HighResTimer() { if (handle) CloseHandle(handle); }
            };
            static HighResTimer timer;
            return [period](Clock::time_point deadline) {
                const auto remaining = deadline - Clock::now();
                if (remaining <= std::chrono::microseconds(200)) return;
                if (timer.handle) {
                    LARGE_INTEGER due{};
                    due.QuadPart = -std::chrono::duration_cast<std::chrono::nanoseconds>(remaining).count() / 100LL;
                    if (SetWaitableTimer(timer.handle, &due, 0, nullptr, nullptr, FALSE)) {
                        WaitForSingleObject(timer.handle, INFINITE);
                        return;
                    }
                }
                std::this_thread::sleep_until(deadline);
            };
#else
            return [period](Clock::time_point deadline) {
                if (Clock::now() < deadline) std::this_thread::sleep_until(deadline);
            };
#endif
        }();
        paceFrame(now + std::chrono::microseconds(16667));
    }
    return 0;
}

void style()
{
    ImGui::StyleColorsDark();
    auto& s = ImGui::GetStyle();
    s.WindowRounding = 0; s.FrameRounding = 4; s.ChildRounding = 5;
    s.WindowPadding = {14,12}; s.FramePadding = {7,5}; s.ItemSpacing = {9,7};
    s.Colors[ImGuiCol_WindowBg] = {0.047f,0.071f,0.10f,1};
    s.Colors[ImGuiCol_ChildBg] = {0.057f,0.091f,0.13f,1};
    s.Colors[ImGuiCol_FrameBg] = {0.09f,0.135f,0.18f,1};
    s.Colors[ImGuiCol_Button] = {0.105f,0.22f,0.255f,1};
    s.Colors[ImGuiCol_ButtonHovered] = {0.15f,0.32f,0.36f,1};
    s.Colors[ImGuiCol_Header] = {0.11f,0.28f,0.31f,1};
    s.Colors[ImGuiCol_CheckMark] = accent;
    s.Colors[ImGuiCol_SliderGrab] = accent;
    s.Colors[ImGuiCol_PlotHistogram] = accent;
}

struct Window {
    GLFWwindow* handle = nullptr;
    Window()
    {
        glfwSetErrorCallback([](int, const char* detail) { std::cerr << detail << '\n'; });
        if (!glfwInit()) throw std::runtime_error("Could not initialize GLFW.");
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,4);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
        glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
        handle = glfwCreateWindow(1440,900,"SlamViewer  /  V4 point cloud replay",nullptr,nullptr);
        if (!handle) { glfwTerminate(); throw std::runtime_error("SlamViewer requires OpenGL 4.3."); }
        glfwSetWindowSizeLimits(handle,900,640,GLFW_DONT_CARE,GLFW_DONT_CARE);
        glfwMakeContextCurrent(handle);
        // A high-refresh desktop does not need to redraw the static point
        // pool at 240 Hz while CUDA is tracking. Keep at least 60 Hz where the
        // monitor supports it, with remaining GPU time available to SLAM.
        const auto* mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
        glfwSwapInterval(0);
        LogInfo("SLAM_VIEWER_DISPLAY refreshHz={} swapInterval=0_paced60", mode ? mode->refreshRate : 0);
        if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)) || !GLAD_GL_VERSION_4_3) {
            glfwDestroyWindow(handle);
            glfwTerminate();
            throw std::runtime_error("The graphics driver did not expose OpenGL 4.3.");
        }
    }
    ~Window() { glfwDestroyWindow(handle); glfwTerminate(); }
};

struct Hud {
    explicit Hud(GLFWwindow* window)
    {
        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        auto& io = ImGui::GetIO();
        io.IniFilename = nullptr;
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        ImFontConfig font;
        font.SizePixels = 15.0f;
        io.Fonts->AddFontDefault(&font);
        style();
        ImGui_ImplGlfw_InitForOpenGL(window,true);
        ImGui_ImplOpenGL3_Init("#version 430 core");
    }
    ~Hud() { ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown(); ImGui::DestroyContext(); }
};
} // namespace
} // namespace slam_viewer

int main(int argc, char** argv)
{
    using namespace slam_viewer;
    try {
        ReplayOptions options;
        const auto program = fs::absolute(argv[0]);
        options.config = program.parent_path() / "algCfg_slam.json";
        fs::path record;
        int recordOnlineFrame = -1;

        // 若本地存在 SlamViewer.json，则优先加载作为双击运行的默认参数（命令行参数可覆盖）。
        auto localCfg = fs::current_path() / "SlamViewer.json";
        if (!fs::is_regular_file(localCfg)) localCfg = program.parent_path() / "SlamViewer.json";
        if (fs::is_regular_file(localCfg)) {
            std::ifstream cfgStream(localCfg);
            if (cfgStream.is_open()) {
                const auto cfg = nlohmann::json::parse(cfgStream);
                const auto cfgDir = localCfg.parent_path();
                auto resolvePath = [&](const std::string& p) -> fs::path {
                    fs::path fp(p);
                    return fp.is_absolute() ? fp : (cfgDir / fp);
                };
                if (cfg.contains("scanDir") && cfg["scanDir"].is_string() && !cfg["scanDir"].get<std::string>().empty()) {
                    options.directory = resolvePath(cfg["scanDir"].get<std::string>());
                }
                if (cfg.contains("source") && cfg["source"].is_string()) {
                    const auto src = cfg["source"].get<std::string>();
                    if (src == "directory") options.source = InputSource::Directory;
                    else if (src == "live") options.source = InputSource::SimulatedLive;
                }
                if (cfg.contains("first") && cfg["first"].is_number_integer()) options.first = cfg["first"].get<int>();
                if (cfg.contains("last") && cfg["last"].is_number_integer()) options.last = cfg["last"].get<int>();
                if (cfg.contains("intervalMs") && cfg["intervalMs"].is_number_integer()) {
                    options.delayMs = cfg["intervalMs"].get<int>();
                }
                if (cfg.contains("config") && cfg["config"].is_string() && !cfg["config"].get<std::string>().empty()) {
                    options.config = resolvePath(cfg["config"].get<std::string>());
                    options.useDemoConfig = false;
                }
                if (cfg.contains("calibration") && cfg["calibration"].is_string() &&
                    !cfg["calibration"].get<std::string>().empty()) {
                    options.calibration = resolvePath(cfg["calibration"].get<std::string>());
                }
                if (cfg.contains("recordDir") && cfg["recordDir"].is_string() &&
                    !cfg["recordDir"].get<std::string>().empty()) {
                    record = resolvePath(cfg["recordDir"].get<std::string>());
                }
            }
        }
        for (int i = 1; i < argc; ++i) {
            const std::string key = argv[i];
            if (key == "--help") {
                std::cout << "SlamViewer --scan <numbered-frame-dir> [--source directory|live --first 45 --last 710] "
                             "[--config <json> --calibration <yml> --interval 40] [--record <output-dir> --record-online-frame <id>]\n";
                return 0;
            }
            if (i+1 >= argc) throw std::runtime_error("Missing value for " + key);
            const std::string value = argv[++i];
            if (key == "--scan") options.directory = value;
            else if (key == "--config") {
                options.config = value;
                options.useDemoConfig = false;
            } else if (key == "--source") {
                if (value == "directory") options.source = InputSource::Directory;
                else if (value == "live") options.source = InputSource::SimulatedLive;
                else throw std::runtime_error("Use --source directory or --source live.");
            }
            else if (key == "--calibration") options.calibration = value;
            else if (key == "--first") options.first = std::stoi(value);
            else if (key == "--last") options.last = std::stoi(value);
            else if (key == "--interval") options.delayMs = std::stoi(value);
            else if (key == "--record") record = value;
            else if (key == "--record-online-frame") recordOnlineFrame = std::stoi(value);
            else throw std::runtime_error("Unknown option: " + key);
        }
        int detectedMin = INT_MAX;
        int detectedMax = -1;
        if (!options.directory.empty() && fs::is_directory(options.directory)) {
            for (const auto& entry : fs::directory_iterator(options.directory)) {
                if (!entry.is_directory()) continue;
                const auto name = entry.path().filename().string();
                if (name.empty() || !std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::isdigit(c) != 0; })) {
                    continue;
                }
                if (!fs::is_regular_file(entry.path() / "0.exr")) continue;
                try {
                    const int idx = std::stoi(name);
                    detectedMin = std::min(detectedMin, idx);
                    detectedMax = std::max(detectedMax, idx);
                } catch (...) {
                }
            }
            if (detectedMax >= 0) {
                if (options.first < detectedMin) options.first = detectedMin;
                if (options.last < 0 || options.last == INT_MAX || options.last > detectedMax) {
                    options.last = detectedMax;
                }
                if (options.last - options.first >= maxFrames) {
                    options.last = options.first + maxFrames - 1;
                }
            }
        }
        if (options.first < 0 || options.last < options.first || options.last == INT_MAX ||
            options.last-options.first >= maxFrames || options.delayMs < 0 || options.delayMs > 250) {
            throw std::runtime_error("Use a valid frame range (up to 4096 frames) and a 0-250 ms interval.");
        }
        if (!record.empty()) {
            if (options.directory.empty()) throw std::runtime_error("--record requires a scan directory.");
            fs::create_directories(record);
        } else if (recordOnlineFrame >= 0) {
            throw std::runtime_error("--record-online-frame requires --record.");
        }
        const auto logs = record.empty() ? fs::current_path() : record;
        auto* logger = aftercure::Log::Init((logs / "slam_viewer.log").string().c_str(),"slam_viewer",true);
        logger->set_level(spdlog::level::info);
        Window window;
        Hud hud(window.handle);
        LogInfo("SLAM_VIEWER_GL renderer={} version={}",reinterpret_cast<const char*>(glGetString(GL_RENDERER)),
            reinterpret_cast<const char*>(glGetString(GL_VERSION)));
        return app(window.handle,options,record,recordOnlineFrame);
    } catch (const std::exception& e) {
        std::cerr << "SlamViewer: " << e.what() << '\n';
        return 1;
    }
}
