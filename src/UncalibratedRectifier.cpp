#include "UncalibratedRectifier.hpp"

#include <stdexcept>
#include <vector>

namespace stereo {

std::pair<cv::Mat, cv::Mat> UncalibratedRectifier::rectifyStereoPair(
    const cv::Mat& leftImage,
    const cv::Mat& rightImage
) const {
    if (leftImage.empty() || rightImage.empty()) {
        throw std::runtime_error("Obrazy wejsciowe do rektyfikacji sa puste.");
    }
    if (leftImage.size() != rightImage.size()) {
        throw std::runtime_error("Obrazy do rektyfikacji musza miec ten sam rozmiar.");
    }

    auto sift = cv::SIFT::create(3000);
    std::vector<cv::KeyPoint> keypointsLeft;
    std::vector<cv::KeyPoint> keypointsRight;
    cv::Mat descriptorsLeft;
    cv::Mat descriptorsRight;

    sift->detectAndCompute(leftImage, cv::noArray(), keypointsLeft, descriptorsLeft);
    sift->detectAndCompute(rightImage, cv::noArray(), keypointsRight, descriptorsRight);

    if (descriptorsLeft.empty() || descriptorsRight.empty()) {
        throw std::runtime_error("Nie wykryto punktow kluczowych SIFT na jednym z obrazow.");
    }

    cv::BFMatcher matcher(cv::NORM_L2);
    std::vector<std::vector<cv::DMatch>> knnMatches;
    matcher.knnMatch(descriptorsLeft, descriptorsRight, knnMatches, 2);

    std::vector<cv::Point2f> pointsLeft;
    std::vector<cv::Point2f> pointsRight;
    for (const auto& pair : knnMatches) {
        if (pair.size() == 2 && pair[0].distance < 0.75f * pair[1].distance) {
            pointsLeft.push_back(keypointsLeft[pair[0].queryIdx].pt);
            pointsRight.push_back(keypointsRight[pair[0].trainIdx].pt);
        }
    }

    if (pointsLeft.size() < 15) {
        throw std::runtime_error("Za malo dopasowanych punktow do estymacji macierzy fundamentalnej.");
    }

    std::vector<unsigned char> inlierMask;
    cv::Mat fundamentalMatrix = cv::findFundamentalMat(
        pointsLeft, pointsRight, cv::FM_RANSAC, 1.5, 0.99, inlierMask
    );

    if (fundamentalMatrix.empty()) {
        throw std::runtime_error("Nie udalo sie wyznaczyc macierzy fundamentalnej.");
    }

    std::vector<cv::Point2f> inlierPointsLeft;
    std::vector<cv::Point2f> inlierPointsRight;
    for (std::size_t i = 0; i < inlierMask.size(); ++i) {
        if (inlierMask[i] != 0) {
            inlierPointsLeft.push_back(pointsLeft[i]);
            inlierPointsRight.push_back(pointsRight[i]);
        }
    }

    cv::Mat homographyLeft;
    cv::Mat homographyRight;
    const bool success = cv::stereoRectifyUncalibrated(
        inlierPointsLeft,
        inlierPointsRight,
        fundamentalMatrix,
        leftImage.size(),
        homographyLeft,
        homographyRight
    );

    if (!success) {
        throw std::runtime_error("Algorytm stereoRectifyUncalibrated nie powiodl sie.");
    }

    cv::Mat rectifiedLeft;
    cv::Mat rectifiedRight;
    cv::warpPerspective(leftImage, rectifiedLeft, homographyLeft, leftImage.size());
    cv::warpPerspective(rightImage, rectifiedRight, homographyRight, rightImage.size());

    return {rectifiedLeft, rectifiedRight};
}

} // namespace stereo
