#include <gtest/gtest.h>

#include "feature_tracks.hpp"

namespace {

std::vector<vio::Feature> parse(const std::string& text) {
    std::istringstream input(text);
    const cv::Mat camera = (cv::Mat_<double>(3, 3) << 100, 0, 320, 0, 100, 240, 0, 0, 1);
    return vio::read_feature_tracks(input, camera, cv::Mat::zeros(1, 5, CV_64F), {640, 480});
}

TEST(FeatureTracks, PreservesIdentityAndUndistortsPixels) {
    const auto features = parse("id,x,y,age\n42,330,220,3\n");
    ASSERT_EQ(features.size(), 1u);
    EXPECT_EQ(features.front().id, 42);
    EXPECT_EQ(features.front().age, 3);
    EXPECT_FLOAT_EQ(features.front().px.x, 330);
    EXPECT_NEAR(features.front().un.x, 0.1, 1e-6);
    EXPECT_NEAR(features.front().un.y, -0.2, 1e-6);
}

TEST(FeatureTracks, ExplicitEmptyFrameIsAllowed) {
    EXPECT_TRUE(parse("id,x,y,age\r\n").empty());
}

TEST(FeatureTracks, RejectsInvalidRows) {
    for (const auto& row : {"1,2,3,0", "-1,2,3,1", "1,-1,3,1", "1,640,3,1", "1,2,480,1",
                            "1,2,3,1,extra", "1,2,3", "1,nan,3,1", "1.5,2,3,1"}) {
        EXPECT_THROW(parse(std::string("id,x,y,age\n") + row + "\n"), std::invalid_argument);
    }
}

TEST(FeatureTracks, RejectsDuplicateIdentity) {
    EXPECT_THROW(parse("id,x,y,age\n4,10,20,1\n4,30,40,1\n"), std::invalid_argument);
}

TEST(FeatureTracks, RejectsMissingHeader) {
    EXPECT_THROW(parse(""), std::invalid_argument);
    EXPECT_THROW(parse("frame,id,x,y\n"), std::invalid_argument);
}

}
