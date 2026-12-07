#pragma once

#include "SlamInterface.h"

#include <glad/glad.h>
#include <array>
#include <memory>

namespace slam_viewer {

constexpr int maxFrames = 4096;

struct PackedPoint {
    float x, y, z;
    std::uint32_t normal, color, frame;
};
using PointBlock = std::shared_ptr<const std::vector<PackedPoint>>;

// std430: one column-major mat4 and one vec4 per committed frame.
struct alignas(16) FrameGpuState {
    Eigen::Matrix<float,4,4,Eigen::DontAlign> pose = Eigen::Matrix4f::Identity();
    Eigen::Matrix<float,4,1,Eigen::DontAlign> appearance = Eigen::Vector4f::Zero(); // glow, correction mm
};
static_assert(sizeof(FrameGpuState) == 80 && sizeof(PackedPoint) == 24);

struct SceneLineVertex {
    float x, y, z, r, g, b, a;
};

struct RenderOptions {
    float pointSize = 2.4f;
    float edlStrength = 48.0f;
    int colorMode = 0;
    bool edl = true;
    bool elliptical = true;
};

class PointCloudSceneRenderer final {
public:
    PointCloudSceneRenderer();
    ~PointCloudSceneRenderer();
    PointCloudSceneRenderer(const PointCloudSceneRenderer&) = delete;
    PointCloudSceneRenderer& operator=(const PointCloudSceneRenderer&) = delete;

    PointBlock append(const mastercontrol::FramePointCloudEvent& event, std::uint32_t slot);
    void clear();
    void draw(int x, int y, int width, int height, const Eigen::Matrix4f& view,
              const Eigen::Matrix4f& projection, float nearPlane, float farPlane,
              const std::vector<FrameGpuState>& frames, const std::vector<SceneLineVertex>& lines,
              const RenderOptions& options);
    std::size_t pointCount() const { return count_; }
    std::size_t allocatedBytes() const;
    double gpuMs() const { return gpuMs_; }

private:
    struct Chunk { GLuint vao = 0, buffer = 0; std::size_t used = 0; };
    void release();
    void resize(int width, int height);
    void addChunk();

    std::vector<Chunk> chunks_;
    std::array<GLuint, 4> timers_{};
    std::array<bool, 4> pending_{};
    std::size_t query_ = 0, count_ = 0, lineBytes_ = 0;
    double gpuMs_ = 0.0;
    GLuint pointProgram_ = 0, edlProgram_ = 0, lineProgram_ = 0;
    GLuint stateBuffer_ = 0, fullscreenVao_ = 0, lineVao_ = 0, lineBuffer_ = 0;
    GLuint fbo_ = 0, color_ = 0, depth_ = 0;
    int width_ = 0, height_ = 0;
};

} // namespace slam_viewer
