#pragma once

#include <filesystem>
#include <opencv2/opencv.hpp>

namespace stereo {

struct CameraCalibration {
    double focalLengthPixels{0.0};
    double principalPointX{0.0};
    double principalPointY{0.0};
    double disparityOffsetPixels{0.0};
    double baselineMeters{0.0};
    int recommendedNumDisparities{128};
};

struct SgbmParameters {
    int minDisparity{0};
    int numDisparities{160};
    int blockSize{5};
    int disp12MaxDiff{1};
    int uniquenessRatio{10};
    int speckleWindowSize{100};
    int speckleRange{32};
    int mode{cv::StereoSGBM::MODE_SGBM};
};

class StereoReconstructor {
public:
    StereoReconstructor() = default;

    CameraCalibration loadMiddleburyCalibration(const std::filesystem::path& calibFilePath, double imageScale = 1.0) const;
    SgbmParameters loadSgbmParameters(const std::filesystem::path& yamlFilePath, int fallbackNumDisparities) const;

    cv::Mat computeDisparityMap(
        const cv::Mat& leftGrayImage,
        const cv::Mat& rightGrayImage,
        const SgbmParameters& parameters
    ) const;

    void saveColorDisparityImage(const cv::Mat& disparityFloat, const std::filesystem::path& outputImagePath) const;

    void exportPointCloudToPly(
        const cv::Mat& disparityFloat,
        const cv::Mat& leftColorImage,
        const CameraCalibration& calibration,
        const std::filesystem::path& outputPlyPath,
        double maxDepthMeters = 10.0
    ) const;
};

} // namespace stereo
