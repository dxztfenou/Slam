#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

int main()
{
    using namespace aidite::slam::tracking_v3;
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    FcgfDescriptorIndex index({});
    if (!index.available()) {
        std::cerr << index.error() << '\n';
        return 1;
    }
    const auto loaded = Clock::now();
    Eigen::Matrix4f expected = Eigen::Matrix4f::Identity();
    expected.topLeftCorner<3, 3>() =
        Eigen::AngleAxisf(0.14F, Eigen::Vector3f::UnitY()).toRotationMatrix();
    expected.col(3).head<3>() = Eigen::Vector3f(1.35F, -1.1F, 1.6F);
    std::vector<float> source, reference, distractor;
    for (int i = 0; i < 65; ++i) {
        for (int j = 0; j < 65; ++j) {
            const float x = (i - 32) * 0.11F;
            const float y = (j - 32) * 0.11F;
            const float z = 0.4F * std::sin(x * 1.1F) + 0.17F * std::sin(y * x) +
                2.5F * std::exp(-0.3F * (x * x + 2.0F * y * y));
            const Eigen::Vector3f point(x, y, z);
            const Eigen::Vector3f target = expected.topLeftCorner<3, 3>() * point + expected.col(3).head<3>();
            source.insert(source.end(), {x, y, z});
            reference.insert(reference.end(), target.data(), target.data() + 3);
            distractor.insert(distractor.end(), {x, y, 0.1F * x});
        }
    }
    if (!index.insert(0, Eigen::Matrix4f::Identity(), distractor.data(), distractor.size() / 3) ||
        !index.insert(1, Eigen::Matrix4f::Identity(), reference.data(), reference.size() / 3)) {
        std::cerr << index.error() << '\n';
        return 1;
    }
    const auto indexed = Clock::now();
    const auto matches = index.query(source.data(), source.size() / 3, 1, false);
    const auto end = Clock::now();
    const auto ms = [](auto interval) {
        return std::chrono::duration<double, std::milli>(interval).count();
    };
    std::cout << "loadMs=" << ms(loaded - start) << " indexMs=" << ms(indexed - loaded)
              << " queryMs=" << ms(end - indexed) << '\n';
    for (const auto& match : matches) {
        const float translation = (match.targetFromQuery.col(3) - expected.col(3)).norm();
        const float rotation = Eigen::AngleAxisf(match.targetFromQuery.topLeftCorner<3, 3>().transpose() *
                                                 expected.topLeftCorner<3, 3>()).angle();
        std::cout << "id=" << match.id << " rank=" << match.rank
                  << " matches=" << match.correspondences << " residualMm=" << match.residualMm
                  << " translationErrorMm=" << translation << " rotationErrorRad=" << rotation << '\n';
        if (match.id == 1 && match.rank == 1 && translation < 0.35F && rotation < 0.08F) {
            return 0;
        }
    }
    std::cerr << index.error() << '\n';
    return 1;
}
