#pragma once

#include <cmath>
#include <fstream>
#include <istream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

#include "frontend.hpp"

namespace vio {

inline std::vector<Feature> read_feature_tracks(std::istream& input, const cv::Mat& camera,
                                               const cv::Mat& distortion, cv::Size image_size) {
    std::string line;
    if (!std::getline(input, line)) throw std::invalid_argument("empty feature file");
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line != "id,x,y,age") throw std::invalid_argument("expected feature header id,x,y,age");
    std::vector<Feature> features;
    std::vector<cv::Point2f> pixels;
    std::set<int64_t> identifiers;
    while (std::getline(input, line)) {
        if (line.empty() || line == "\r") continue;
        std::istringstream row(line);
        int64_t identifier;
        double pixel_x, pixel_y;
        int age;
        char separator_one, separator_two, separator_three;
        if (!(row >> identifier >> separator_one >> pixel_x >> separator_two >> pixel_y >> separator_three >> age)
            || separator_one != ',' || separator_two != ',' || separator_three != ',') {
            throw std::invalid_argument("malformed feature row");
        }
        row >> std::ws;
        if (!row.eof() || identifier < 0 || age < 1 || !std::isfinite(pixel_x) || !std::isfinite(pixel_y)
            || pixel_x < 0 || pixel_y < 0 || pixel_x >= image_size.width || pixel_y >= image_size.height) {
            throw std::invalid_argument("invalid feature value");
        }
        if (!identifiers.insert(identifier).second) throw std::invalid_argument("duplicate feature id in frame");
        const cv::Point2f pixel(static_cast<float>(pixel_x), static_cast<float>(pixel_y));
        pixels.push_back(pixel);
        features.push_back({identifier, pixel, {}, age});
    }
    if (!pixels.empty()) {
        std::vector<cv::Point2f> normalized;
        cv::undistortPoints(pixels, normalized, camera, distortion);
        for (std::size_t index = 0; index < features.size(); ++index) features[index].un = normalized[index];
    }
    return features;
}

inline std::vector<Feature> load_feature_tracks(const std::string& path, const cv::Mat& camera,
                                               const cv::Mat& distortion, cv::Size image_size) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open feature file: " + path);
    return read_feature_tracks(input, camera, distortion, image_size);
}

}
