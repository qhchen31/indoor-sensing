#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <exception>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>

// Plain C ABI is private to the worker. Coordinates are metres; matrices
// row-major.
extern "C" int indoor_gicp_align(const float* source, int source_count,
                                   const float* target, int target_count,
                                   const double* initial, double max_distance,
                                   int max_iterations, double* transform,
                                   double* fitness) noexcept {
    try {
        if (source_count < 20 || target_count < 20 || max_distance <= 0 ||
            max_iterations < 1)
            return -1;
        using Cloud = pcl::PointCloud<pcl::PointXYZ>;
        Cloud::Ptr src(new Cloud), dst(new Cloud);
        src->resize(source_count);
        dst->resize(target_count);
        for (int i = 0; i < source_count; ++i)
            (*src)[i] = pcl::PointXYZ(source[3 * i], source[3 * i + 1],
                                      source[3 * i + 2]);
        for (int i = 0; i < target_count; ++i)
            (*dst)[i] = pcl::PointXYZ(target[3 * i], target[3 * i + 1],
                                      target[3 * i + 2]);
        Eigen::Matrix4f guess;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                guess(r, c) = static_cast<float>(initial[4 * r + c]);
        pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ>
            gicp;
        gicp.setInputSource(src);
        gicp.setInputTarget(dst);
        gicp.setMaximumIterations(max_iterations);
        gicp.setMaxCorrespondenceDistance(max_distance);
        gicp.setTransformationEpsilon(1e-8);
        gicp.setEuclideanFitnessEpsilon(1e-8);
        gicp.setRANSACIterations(0);
        Cloud aligned;
        gicp.align(aligned, guess);
        if (!gicp.hasConverged())
            return 0;
        const auto result = gicp.getFinalTransformation();
        if (!result.allFinite())
            return -2;
        *fitness = gicp.getFitnessScore(max_distance * max_distance);
        if (!std::isfinite(*fitness))
            return -2;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                transform[4 * r + c] = result(r, c);
        return 1;
    } catch (const std::exception&) {
        return -3;
    }
}
