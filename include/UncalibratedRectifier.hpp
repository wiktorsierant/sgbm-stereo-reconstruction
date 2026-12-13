#pragma once

#include <opencv2/opencv.hpp>
#include <utility>

namespace stereo {

class UncalibratedRectifier {
public:
    UncalibratedRectifier() = default;

    std::pair<cv::Mat, cv::Mat> rectifyStereoPair(
        const cv::Mat& leftImage,
        const cv::Mat& rightImage
    ) const;
};

} // namespace stereo
