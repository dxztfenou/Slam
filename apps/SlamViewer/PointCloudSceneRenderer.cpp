#include "PointCloudSceneRenderer.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace slam_viewer {
namespace {
constexpr std::size_t chunkPoints = 256 * 1024U;

constexpr auto pointVs = R"GLSL(#version 430 core
layout(location=0) in vec3 pos;
layout(location=1) in uint packedNormal;
layout(location=2) in uint packedColor;
layout(location=3) in uint frameIndex;
struct FrameGpuState { mat4 pose; vec4 appearance; };
layout(std430, binding=0) readonly buffer FrameStates { FrameGpuState frames[]; };
uniform mat4 view, projection;
uniform float pointSize;
uniform int colorMode;
out vec3 color;
out vec3 nView;
out float glow;
out float heat;
void main() {
    FrameGpuState frame = frames[frameIndex];
    mat4 modelView = view * frame.pose;
    vec4 p = modelView * vec4(pos, 1);
    gl_Position = projection * p;
    gl_PointSize = clamp(pointSize * 150.0 / max(-p.z, 1.0), 1.5, 8.0);
    vec3 n = unpackSnorm4x8(packedNormal).xyz;
    nView = dot(n,n) > 0.1 ? normalize(mat3(modelView) * n) : vec3(0);
    color = unpackUnorm4x8(packedColor).rgb;
    heat = clamp(log2(1.0 + frame.appearance.y) / 3.0, 0.0, 1.0);
    glow = frame.appearance.x;
    if (colorMode == 1) {
        color = 0.58 + 0.25 * cos(6.28318 *
            (fract(float(frameIndex) * 0.618034) + vec3(0, 0.3333, 0.6667)));
    } else if (colorMode == 2) {
        color = mix(vec3(0.14,0.38,0.74), vec3(1.0,0.28,0.10), heat);
    }
}
)GLSL";

constexpr auto pointFs = R"GLSL(#version 430 core
in vec3 color;
in vec3 nView;
in float glow;
in float heat;
uniform bool elliptical;
layout(location=0) out vec4 outColor;
void main() {
    vec2 splat = (gl_PointCoord - 0.5) * 2.0 * vec2(1,-1);
    float nz = abs(nView.z);
    float xy = length(nView.xy);
    if (elliptical && xy > 0.01) {
        vec2 axis = nView.xy / xy;
        splat += axis * dot(axis, splat) * (1.0 / max(nz,0.53) - 1.0);
    }
    if (dot(splat,splat) > 1.0) discard;
    float diffuse = dot(nView,nView) > 0.1 ? abs(dot(nView,normalize(vec3(-0.27,0.3,1)))) : 0.85;
    vec3 lit = color * (0.63 + 0.37*diffuse);
    vec3 tint = mix(vec3(0.19,0.89,1.0), vec3(1.0,0.69,0.20), heat);
    outColor = vec4(mix(lit, tint, glow*(0.64 + 0.35*pow(1.0-nz, 2.2))), 1);
}
)GLSL";

constexpr auto fullscreenVs = R"GLSL(#version 430 core
out vec2 uv;
void main() {
    uv = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    gl_Position = vec4(uv * 2.0 - 1.0, 0, 1);
}
)GLSL";

constexpr auto edlFs = R"GLSL(#version 430 core
in vec2 uv;
layout(binding=0) uniform sampler2D colorTex;
layout(binding=1) uniform sampler2D depthTex;
uniform vec2 inverseSize, planes;
uniform float strength;
out vec4 color;
float logDepth(float d) {
    return log2((planes.x * planes.y) / (planes.y - d*(planes.y - planes.x)));
}
void main() {
    float d = texture(depthTex, uv).r;
    if (d >= 1.0) {
        float vignette = smoothstep(0.0,0.7,length((uv-0.5)*vec2(1.15,1.0)));
        color = vec4(mix(vec3(0.082,0.125,0.167), vec3(0.036,0.058,0.088), vignette), 1);
        return;
    }
    float shade = 0.0;
    if (strength > 0.0) {
        const vec2 offsets[8] = vec2[8](vec2(1,0),vec2(-1,0),vec2(0,1),vec2(0,-1),
            vec2(1,1),vec2(-1,-1),vec2(1,-1),vec2(-1,1));
        float center = logDepth(d);
        for (int i=0; i<8; ++i) {
            float nearD = texture(depthTex, uv+offsets[i]*2.25*inverseSize).r;
            shade += nearD >= 1.0 ? 0.003 : max(0.0, center-logDepth(nearD)-0.00065);
        }
    }
    color = vec4(texture(colorTex, uv).rgb * max(0.30, exp(-0.125*strength*shade)), 1);
}
)GLSL";

constexpr auto lineVs = R"GLSL(#version 430 core
layout(location=0) in vec3 pos;
layout(location=1) in vec4 rgba;
uniform mat4 viewProjection;
out vec4 vColor;
void main() { vColor = rgba; gl_Position = viewProjection * vec4(pos,1); }
)GLSL";
constexpr auto lineFs = R"GLSL(#version 430 core
in vec4 vColor;
out vec4 color;
void main() { color = vColor; }
)GLSL";

GLuint compile(GLenum stage, const char* source)
{
    const auto shader = glCreateShader(stage);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (ok) return shader;
    char log[4096]{};
    glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
    glDeleteShader(shader);
    throw std::runtime_error(log);
}

GLuint program(const char* vertex, const char* fragment)
{
    const auto vs = compile(GL_VERTEX_SHADER, vertex);
    GLuint fs = 0;
    try { fs = compile(GL_FRAGMENT_SHADER, fragment); }
    catch (...) { glDeleteShader(vs); throw; }
    const auto id = glCreateProgram();
    glAttachShader(id, vs);
    glAttachShader(id, fs);
    glLinkProgram(id);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint ok = 0;
    glGetProgramiv(id, GL_LINK_STATUS, &ok);
    if (ok) return id;
    char log[4096]{};
    glGetProgramInfoLog(id, sizeof(log), nullptr, log);
    glDeleteProgram(id);
    throw std::runtime_error(log);
}

std::uint32_t pack(const Eigen::Vector3f& v, bool signedValue)
{
    std::uint32_t bits = 0;
    for (int i = 0; i < 3; ++i) {
        const auto byte = static_cast<std::uint8_t>(std::lround(
            std::clamp(v[i], signedValue ? -1.0f : 0.0f, 1.0f) * (signedValue ? 127.0f : 255.0f)));
        bits |= std::uint32_t(byte) << (i * 8);
    }
    return bits;
}

void texture(GLuint id, int width, int height, GLint internal, GLenum format, GLenum type)
{
    glBindTexture(GL_TEXTURE_2D, id);
    glTexImage2D(GL_TEXTURE_2D, 0, internal, width, height, 0, format, type, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}
} // namespace

PointCloudSceneRenderer::PointCloudSceneRenderer()
{
    try {
        pointProgram_ = program(pointVs, pointFs);
        edlProgram_ = program(fullscreenVs, edlFs);
        lineProgram_ = program(lineVs, lineFs);
        glGenFramebuffers(1, &fbo_);
        glGenTextures(1, &color_);
        glGenTextures(1, &depth_);
        glGenVertexArrays(1, &fullscreenVao_);
        glGenVertexArrays(1, &lineVao_);
        glGenBuffers(1, &stateBuffer_);
        glGenBuffers(1, &lineBuffer_);
        glGenQueries(static_cast<GLsizei>(timers_.size()), timers_.data());
        glBindVertexArray(lineVao_);
        glBindBuffer(GL_ARRAY_BUFFER, lineBuffer_);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(SceneLineVertex), nullptr);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(SceneLineVertex),
            reinterpret_cast<const void*>(offsetof(SceneLineVertex, r)));
        glBindVertexArray(0);
    } catch (...) {
        release();
        throw;
    }
}

PointCloudSceneRenderer::~PointCloudSceneRenderer() { release(); }

void PointCloudSceneRenderer::release()
{
    clear();
    glDeleteQueries(static_cast<GLsizei>(timers_.size()), timers_.data());
    glDeleteBuffers(1, &stateBuffer_);
    glDeleteBuffers(1, &lineBuffer_);
    glDeleteVertexArrays(1, &fullscreenVao_);
    glDeleteVertexArrays(1, &lineVao_);
    glDeleteTextures(1, &color_);
    glDeleteTextures(1, &depth_);
    glDeleteFramebuffers(1, &fbo_);
    if (pointProgram_) glDeleteProgram(pointProgram_);
    if (edlProgram_) glDeleteProgram(edlProgram_);
    if (lineProgram_) glDeleteProgram(lineProgram_);
}

void PointCloudSceneRenderer::clear()
{
    for (auto& chunk : chunks_) {
        glDeleteBuffers(1, &chunk.buffer);
        glDeleteVertexArrays(1, &chunk.vao);
    }
    chunks_.clear();
    count_ = 0;
}

void PointCloudSceneRenderer::addChunk()
{
    auto& chunk = chunks_.emplace_back();
    glGenVertexArrays(1, &chunk.vao);
    glGenBuffers(1, &chunk.buffer);
    glBindVertexArray(chunk.vao);
    glBindBuffer(GL_ARRAY_BUFFER, chunk.buffer);
    glBufferData(GL_ARRAY_BUFFER, chunkPoints * sizeof(PackedPoint), nullptr, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(PackedPoint), nullptr);
    for (GLuint i = 1; i < 4; ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribIPointer(i, 1, GL_UNSIGNED_INT, sizeof(PackedPoint),
            reinterpret_cast<const void*>(offsetof(PackedPoint, normal) + (i - 1U) * sizeof(std::uint32_t)));
    }
}

PointBlock PointCloudSceneRenderer::append(const mastercontrol::FramePointCloudEvent& event, std::uint32_t slot)
{
    auto block = std::make_shared<std::vector<PackedPoint>>();
    block->reserve(event.pointsCam.size());
    const bool hasNormal = event.normalsCam.size() == event.pointsCam.size();
    const bool hasColor = event.colorsRgb.size() == event.pointsCam.size();
    for (std::size_t i = 0; i < event.pointsCam.size(); ++i) {
        const auto& p = event.pointsCam[i];
        if (!p.allFinite()) continue;
        block->push_back({p.x(), p.y(), p.z(), hasNormal ? pack(event.normalsCam[i], true) : 0U,
            hasColor ? pack(event.colorsRgb[i], false) : 0xC7DEEFU, slot});
    }
    for (std::size_t offset = 0; offset < block->size();) {
        if (chunks_.empty() || chunks_.back().used == chunkPoints) addChunk();
        auto& chunk = chunks_.back();
        const auto size = std::min(chunkPoints - chunk.used, block->size() - offset);
        glBindBuffer(GL_ARRAY_BUFFER, chunk.buffer);
        glBufferSubData(GL_ARRAY_BUFFER, chunk.used * sizeof(PackedPoint), size * sizeof(PackedPoint),
            block->data() + offset);
        chunk.used += size;
        offset += size;
    }
    count_ += block->size();
    return block;
}

void PointCloudSceneRenderer::resize(int width, int height)
{
    if (width_ == width && height_ == height) return;
    width_ = width;
    height_ = height;
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    texture(color_, width, height, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE);
    texture(depth_, width, height, GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth_, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        throw std::runtime_error("Could not allocate the point cloud render targets.");
    }
}

std::size_t PointCloudSceneRenderer::allocatedBytes() const
{
    return chunks_.size() * chunkPoints * sizeof(PackedPoint) + maxFrames * sizeof(FrameGpuState) +
        static_cast<std::size_t>(width_) * height_ * 8U + lineBytes_;
}

void PointCloudSceneRenderer::draw(int x, int y, int width, int height, const Eigen::Matrix4f& view,
    const Eigen::Matrix4f& projection, float nearPlane, float farPlane,
    const std::vector<FrameGpuState>& frames, const std::vector<SceneLineVertex>& lines,
    const RenderOptions& options)
{
    if (width <= 0 || height <= 0) return;
    resize(width, height);
    if (pending_[query_]) {
        GLint ready = 0;
        glGetQueryObjectiv(timers_[query_], GL_QUERY_RESULT_AVAILABLE, &ready);
        if (ready) {
            GLuint64 elapsed = 0;
            glGetQueryObjectui64v(timers_[query_], GL_QUERY_RESULT, &elapsed);
            gpuMs_ = static_cast<double>(elapsed) * 1e-6;
            pending_[query_] = false;
        }
    }
    const bool time = !pending_[query_];
    if (time) glBeginQuery(GL_TIME_ELAPSED, timers_[query_]);

    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, width, height);
    glClearColor(0, 0, 0, 1);
    glDepthMask(GL_TRUE);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glDisable(GL_BLEND);
    if (!frames.empty()) {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, stateBuffer_);
        glBufferData(GL_SHADER_STORAGE_BUFFER, maxFrames * sizeof(FrameGpuState), nullptr, GL_STREAM_DRAW);
        glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, frames.size() * sizeof(FrameGpuState), frames.data());
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, stateBuffer_);
        glUseProgram(pointProgram_);
        glUniformMatrix4fv(glGetUniformLocation(pointProgram_, "view"), 1, GL_FALSE, view.data());
        glUniformMatrix4fv(glGetUniformLocation(pointProgram_, "projection"), 1, GL_FALSE, projection.data());
        glUniform1f(glGetUniformLocation(pointProgram_, "pointSize"), options.pointSize);
        glUniform1i(glGetUniformLocation(pointProgram_, "colorMode"), options.colorMode);
        glUniform1i(glGetUniformLocation(pointProgram_, "elliptical"), options.elliptical);
        for (const auto& chunk : chunks_) {
            glBindVertexArray(chunk.vao);
            glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(chunk.used));
        }
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(x, y, width, height);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(edlProgram_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, color_);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, depth_);
    glUniform2f(glGetUniformLocation(edlProgram_, "inverseSize"), 1.0f / width, 1.0f / height);
    glUniform2f(glGetUniformLocation(edlProgram_, "planes"), nearPlane, farPlane);
    glUniform1f(glGetUniformLocation(edlProgram_, "strength"), options.edl ? options.edlStrength : 0.0f);
    glBindVertexArray(fullscreenVao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    if (!lines.empty()) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(lineProgram_);
        const Eigen::Matrix4f vp = projection * view;
        glUniformMatrix4fv(glGetUniformLocation(lineProgram_, "viewProjection"), 1, GL_FALSE, vp.data());
        glBindVertexArray(lineVao_);
        glBindBuffer(GL_ARRAY_BUFFER, lineBuffer_);
        lineBytes_ = lines.size() * sizeof(SceneLineVertex);
        glBufferData(GL_ARRAY_BUFFER, lineBytes_, lines.data(), GL_STREAM_DRAW);
        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(lines.size()));
        glDisable(GL_BLEND);
    }
    glActiveTexture(GL_TEXTURE0);
    glBindVertexArray(0);
    glUseProgram(0);
    if (time) {
        glEndQuery(GL_TIME_ELAPSED);
        pending_[query_] = true;
    }
    query_ = (query_ + 1U) % timers_.size();
}
} // namespace slam_viewer
