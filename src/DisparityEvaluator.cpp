#include "DisparityEvaluator.hpp"

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>

namespace stereo {

namespace {

float readPfmScaleFactor(const std::filesystem::path& pfmPath) {
    std::ifstream file(pfmPath, std::ios::binary);
    if (!file.is_open()) {
        return 1.0f;
    }
    std::string magic, dims, scaleLine;
    if (std::getline(file, magic) && std::getline(file, dims) && std::getline(file, scaleLine)) {
        try {
            const float scale = std::abs(std::stof(scaleLine));
            if (scale > 0.0f && scale < 1.0f) {
                return scale;
            }
        } catch (...) {
            // Ignorujemy bledy parsowania
        }
    }
    return 1.0f;
}

} // namespace

cv::Mat DisparityEvaluator::loadGroundTruthDisparity(
    const std::filesystem::path& groundTruthPath,
    double imageScale
) const {
    cv::Mat groundTruth = cv::imread(groundTruthPath.string(), cv::IMREAD_UNCHANGED);
    if (groundTruth.empty()) {
        throw std::runtime_error("Nie mozna wczytac referencyjnej mapy dysparycji: " + groundTruthPath.string());
    }

    cv::Mat groundTruthFloat;
    groundTruth.convertTo(groundTruthFloat, CV_32F);

    // Korygujemy wspolczynnik skali z naglowka pliku PFM (np. 1/255 = 0.003922)
    const float pfmScale = readPfmScaleFactor(groundTruthPath);
    if (pfmScale != 1.0f) {
        groundTruthFloat *= pfmScale;
    }

    if (imageScale != 1.0) {
        cv::resize(groundTruthFloat, groundTruthFloat, cv::Size(), imageScale, imageScale, cv::INTER_NEAREST);
        // Wartosc dysparycji w pikselach skaluje sie liniowo wraz z rozdzielczoscia obrazu
        groundTruthFloat *= static_cast<float>(imageScale);
    }

    return groundTruthFloat;
}

EvaluationMetrics DisparityEvaluator::evaluate(
    const cv::Mat& computedDisparityFloat,
    const cv::Mat& groundTruthDisparityFloat
) const {
    if (computedDisparityFloat.size() != groundTruthDisparityFloat.size()) {
        throw std::runtime_error("Wymiary obliczonej mapy dysparycji i referencji roznia sie.");
    }

    double sumAbsoluteError{0.0};
    double sumSquaredError{0.0};
    std::size_t badPixels1Px{0};
    std::size_t badPixels2Px{0};
    std::size_t validCount{0};

    for (int row = 0; row < computedDisparityFloat.rows; ++row) {
        const float* predRow = computedDisparityFloat.ptr<float>(row);
        const float* gtRow = groundTruthDisparityFloat.ptr<float>(row);

        for (int col = 0; col < computedDisparityFloat.cols; ++col) {
            const float pred = predRow[col];
            const float gt = gtRow[col];

            // Pomijamy piksele przesloniete (inf w plikach PFM) oraz nieobliczone (<= 0)
            if (pred <= 0.0f || !std::isfinite(pred) || gt <= 0.0f || !std::isfinite(gt)) {
                continue;
            }

            const double absError = std::abs(static_cast<double>(pred) - static_cast<double>(gt));
            sumAbsoluteError += absError;
            sumSquaredError += absError * absError;

            if (absError > 1.0) {
                ++badPixels1Px;
            }
            if (absError > 2.0) {
                ++badPixels2Px;
            }
            ++validCount;
        }
    }

    if (validCount == 0) {
        throw std::runtime_error("Brak wspolnych poprawnych pikseli do ewaluacji.");
    }

    EvaluationMetrics metrics{};
    metrics.validPixelCount = validCount;
    metrics.meanAbsoluteError = sumAbsoluteError / static_cast<double>(validCount);
    metrics.rootMeanSquaredError = std::sqrt(sumSquaredError / static_cast<double>(validCount));
    metrics.badPixelRate1PxPercent = (100.0 * static_cast<double>(badPixels1Px)) / static_cast<double>(validCount);
    metrics.badPixelRate2PxPercent = (100.0 * static_cast<double>(badPixels2Px)) / static_cast<double>(validCount);

    return metrics;
}

} // namespace stereo