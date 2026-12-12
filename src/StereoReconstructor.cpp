#include "StereoReconstructor.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace stereo {

namespace {

std::vector<double> parseMatrixValues(const std::string& rawLine) {
    const auto openBracketPos = rawLine.find('[');
    const auto closeBracketPos = rawLine.find(']');
    if (openBracketPos == std::string::npos || closeBracketPos == std::string::npos || closeBracketPos <= openBracketPos) {
        throw std::runtime_error("Niepoprawny format macierzy w pliku kalibracyjnym: " + rawLine);
    }

    std::string content = rawLine.substr(openBracketPos + 1, closeBracketPos - openBracketPos - 1);
    std::replace(content.begin(), content.end(), ';', ' ');

    std::istringstream stream(content);
    std::vector<double> values;
    double number{0.0};
    while (stream >> number) {
        values.push_back(number);
    }
    return values;
}

int alignToMultipleOf16(int value) {
    if (value <= 16) {
        return 16;
    }
    return ((value + 15) / 16) * 16;
}

} // namespace

CameraCalibration StereoReconstructor::loadMiddleburyCalibration(
    const std::filesystem::path& calibFilePath,
    double imageScale
) const {
    std::ifstream inputFile(calibFilePath);
    if (!inputFile.is_open()) {
        throw std::runtime_error("Nie mozna otworzyc pliku kalibracyjnego: " + calibFilePath.string());
    }

    CameraCalibration calibration{};
    std::string line;

    while (std::getline(inputFile, line)) {
        if (line.rfind("cam0=", 0) == 0) {
            const auto values = parseMatrixValues(line);
            if (values.size() >= 6) {
                calibration.focalLengthPixels = values[0] * imageScale;
                calibration.principalPointX = values[2] * imageScale;
                calibration.principalPointY = values[5] * imageScale;
            }
        } else if (line.rfind("doffs=", 0) == 0) {
            calibration.disparityOffsetPixels = std::stod(line.substr(6)) * imageScale;
        } else if (line.rfind("baseline=", 0) == 0) {
            // W plikach Middlebury baza jest w milimetrach -> przeliczamy na metry
            calibration.baselineMeters = std::stod(line.substr(9)) / 1000.0;
        } else if (line.rfind("ndisp=", 0) == 0) {
            const int rawNdisp = std::stoi(line.substr(6));
            calibration.recommendedNumDisparities = alignToMultipleOf16(static_cast<int>(std::ceil(rawNdisp * imageScale)));
        }
    }

    if (calibration.focalLengthPixels <= 0.0 || calibration.baselineMeters <= 0.0) {
        throw std::runtime_error("Brak wymaganych parametrow (cam0/baseline) w pliku: " + calibFilePath.string());
    }

    return calibration;
}

SgbmParameters StereoReconstructor::loadSgbmParameters(
    const std::filesystem::path& yamlFilePath,
    int fallbackNumDisparities
) const {
    SgbmParameters params{};
    params.numDisparities = alignToMultipleOf16(fallbackNumDisparities);

    if (!std::filesystem::exists(yamlFilePath)) {
        std::cout << "[INFO] Brak pliku " << yamlFilePath << " - uzywam domyslnych parametrow SGBM.\n";
        return params;
    }

    cv::FileStorage storage(yamlFilePath.string(), cv::FileStorage::READ);
    if (!storage.isOpened()) {
        return params;
    }

    if (!storage["minDisparity"].empty()) storage["minDisparity"] >> params.minDisparity;
    if (!storage["numDisparities"].empty()) {
        int yamlNdisp{0};
        storage["numDisparities"] >> yamlNdisp;
        if (yamlNdisp > 0) {
            params.numDisparities = alignToMultipleOf16(yamlNdisp);
        }
    }
    if (!storage["blockSize"].empty()) storage["blockSize"] >> params.blockSize;
    if (!storage["disp12MaxDiff"].empty()) storage["disp12MaxDiff"] >> params.disp12MaxDiff;
    if (!storage["uniquenessRatio"].empty()) storage["uniquenessRatio"] >> params.uniquenessRatio;
    if (!storage["speckleWindowSize"].empty()) storage["speckleWindowSize"] >> params.speckleWindowSize;
    if (!storage["speckleRange"].empty()) storage["speckleRange"] >> params.speckleRange;

    return params;
}

cv::Mat StereoReconstructor::computeDisparityMap(
    const cv::Mat& leftGrayImage,
    const cv::Mat& rightGrayImage,
    const SgbmParameters& parameters
) const {
    if (leftGrayImage.empty() || rightGrayImage.empty()) {
        throw std::runtime_error("Obrazy wejsciowe do obliczenia dysparycji sa puste.");
    }
    if (leftGrayImage.size() != rightGrayImage.size()) {
        throw std::runtime_error("Obrazy lewy i prawy maja rozne wymiary.");
    }

    const int channels = leftGrayImage.channels();
    const int p1 = 8 * channels * parameters.blockSize * parameters.blockSize;
    const int p2 = 32 * channels * parameters.blockSize * parameters.blockSize;

    auto sgbm = cv::StereoSGBM::create(
        parameters.minDisparity,
        parameters.numDisparities,
        parameters.blockSize,
        p1,
        p2,
        parameters.disp12MaxDiff,
        63, // preFilterCap
        parameters.uniquenessRatio,
        parameters.speckleWindowSize,
        parameters.speckleRange,
        parameters.mode
    );

    cv::Mat rawDisparity16S;
    sgbm->compute(leftGrayImage, rightGrayImage, rawDisparity16S);

    cv::Mat disparityFloat32;
    rawDisparity16S.convertTo(disparityFloat32, CV_32F, 1.0 / 16.0);
    return disparityFloat32;
}

void StereoReconstructor::saveColorDisparityImage(
    const cv::Mat& disparityFloat,
    const std::filesystem::path& outputImagePath
) const {
    cv::Mat validMask = disparityFloat > 0.0f;
    double minVal{0.0};
    double maxVal{0.0};
    cv::minMaxLoc(disparityFloat, &minVal, &maxVal, nullptr, nullptr, validMask);

    cv::Mat normalized8U;
    if (maxVal > minVal) {
        disparityFloat.convertTo(normalized8U, CV_8U, 255.0 / (maxVal - minVal), -minVal * 255.0 / (maxVal - minVal));
    } else {
        normalized8U = cv::Mat::zeros(disparityFloat.size(), CV_8U);
    }

    cv::Mat colorDisparity;
    cv::applyColorMap(normalized8U, colorDisparity, cv::COLORMAP_TURBO);
    colorDisparity.setTo(cv::Scalar(0, 0, 0), ~validMask);

    if (outputImagePath.has_parent_path()) {
        std::filesystem::create_directories(outputImagePath.parent_path());
    }
    cv::imwrite(outputImagePath.string(), colorDisparity);
}

void StereoReconstructor::exportPointCloudToPly(
    const cv::Mat& disparityFloat,
    const cv::Mat& leftColorImage,
    const CameraCalibration& calibration,
    const std::filesystem::path& outputPlyPath,
    double maxDepthMeters
) const {
    struct ColoredPoint3D {
        float x;
        float y;
        float z;
        unsigned char r;
        unsigned char g;
        unsigned char b;
    };

    std::vector<ColoredPoint3D> validPoints;
    validPoints.reserve(static_cast<size_t>(disparityFloat.rows * disparityFloat.cols / 2));

    for (int row = 0; row < disparityFloat.rows; ++row) {
        const float* dispRow = disparityFloat.ptr<float>(row);
        const cv::Vec3b* colorRow = leftColorImage.ptr<cv::Vec3b>(row);

        for (int col = 0; col < disparityFloat.cols; ++col) {
            const float disparity = dispRow[col];
            if (disparity <= 0.0f || !std::isfinite(disparity)) {
                continue;
            }

            const double effectiveDisparity = static_cast<double>(disparity) + calibration.disparityOffsetPixels;
            if (effectiveDisparity <= 0.0) {
                continue;
            }

            const double z = (calibration.focalLengthPixels * calibration.baselineMeters) / effectiveDisparity;
            if (z <= 0.0 || z > maxDepthMeters) {
                continue;
            }

            const double x = ((static_cast<double>(col) - calibration.principalPointX) * z) / calibration.focalLengthPixels;
            // Odwracamy os Y, aby chmura w CloudCompare nie byla do gory nogami
            const double y = -((static_cast<double>(row) - calibration.principalPointY) * z) / calibration.focalLengthPixels;

            const cv::Vec3b bgr = colorRow[col];
            validPoints.push_back(ColoredPoint3D{
                static_cast<float>(x),
                static_cast<float>(y),
                static_cast<float>(-z),
                bgr[2],
                bgr[1],
                bgr[0]
            });
        }
    }

    if (outputPlyPath.has_parent_path()) {
        std::filesystem::create_directories(outputPlyPath.parent_path());
    }

    std::ofstream plyFile(outputPlyPath);
    if (!plyFile.is_open()) {
        throw std::runtime_error("Nie mozna utworzyc pliku PLY: " + outputPlyPath.string());
    }

    plyFile << "ply\n"
            << "format ascii 1.0\n"
            << "element vertex " << validPoints.size() << "\n"
            << "property float x\n"
            << "property float y\n"
            << "property float z\n"
            << "property uchar red\n"
            << "property uchar green\n"
            << "property uchar blue\n"
            << "end_header\n";

    for (const auto& pt : validPoints) {
        plyFile << pt.x << ' ' << pt.y << ' ' << pt.z << ' '
                << static_cast<int>(pt.r) << ' '
                << static_cast<int>(pt.g) << ' '
                << static_cast<int>(pt.b) << '\n';
    }

    std::cout << "[OK] Zapisano chmure punktow (" << validPoints.size() << " punktow) do: " << outputPlyPath << '\n';
}

} // namespace stereo
