#pragma once

#include <cstddef>
#include <filesystem>
#include <opencv2/opencv.hpp>

namespace stereo {

struct EvaluationMetrics {
    double meanAbsoluteError{0.0};
    double rootMeanSquaredError{0.0};
    double badPixelRate1PxPercent{0.0};
    double badPixelRate2PxPercent{0.0};
    std::size_t validPixelCount{0};
};

class DisparityEvaluator {
public:
    DisparityEvaluator() = default;

    cv::Mat loadGroundTruthDisparity(const std::filesystem::path& groundTruthPath, double imageScale = 1.0) const;

    EvaluationMetrics evaluate(
        const cv::Mat& computedDisparityFloat,
        const cv::Mat& groundTruthDisparityFloat
    ) const;
};

} // namespace stereo