#include "detection_logic.hpp"

#include <gtest/gtest.h>
#include <limits>

using pokedex::DetectionCandidate;
using pokedex::SelectedDetection;
using pokedex::select_best_detection;

namespace {
constexpr int kPokemonClasses = 150;
constexpr float kThreshold = 0.25f;

DetectionCandidate make_detection(float score, int category,
                                  float x1 = 10, float y1 = 20,
                                  float x2 = 100, float y2 = 120) {
    return DetectionCandidate{score, category, {x1, y1, x2, y2}};
}
}  // namespace

TEST(DetectionSelection, SelectsSingleValidPokemon) {
    DetectionCandidate input[] = {make_detection(0.80f, 25)};
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
    EXPECT_FLOAT_EQ(output.score, 0.80f);
    EXPECT_EQ(output.category, 25);
}

TEST(DetectionSelection, SelectsHighestConfidence) {
    DetectionCandidate input[] = {
        make_detection(0.40f, 10), make_detection(0.91f, 42), make_detection(0.70f, 8)
    };
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 3, kPokemonClasses, kThreshold, &output));
    EXPECT_EQ(output.category, 42);
    EXPECT_FLOAT_EQ(output.score, 0.91f);
}

TEST(DetectionSelection, EmptyListReturnsFalse) {
    SelectedDetection output{};
    EXPECT_FALSE(select_best_detection(nullptr, 0, kPokemonClasses, kThreshold, &output));
}

TEST(DetectionSelection, ScoreBelowThresholdIsRejected) {
    DetectionCandidate input[] = {make_detection(0.249f, 1)};
    SelectedDetection output{};
    EXPECT_FALSE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
}

TEST(DetectionSelection, ScoreExactlyAtThresholdIsAccepted) {
    DetectionCandidate input[] = {make_detection(0.25f, 1)};
    SelectedDetection output{};
    EXPECT_TRUE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
}

TEST(DetectionSelection, MaximumScoreIsAccepted) {
    DetectionCandidate input[] = {make_detection(1.0f, 149)};
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
    EXPECT_FLOAT_EQ(output.score, 1.0f);
}

TEST(DetectionSelection, FirstClassIndexIsAccepted) {
    DetectionCandidate input[] = {make_detection(0.8f, 0)};
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
    EXPECT_EQ(output.category, 0);
}

TEST(DetectionSelection, LastClassIndexIsAccepted) {
    DetectionCandidate input[] = {make_detection(0.8f, 149)};
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
    EXPECT_EQ(output.category, 149);
}

TEST(DetectionSelection, ClassIndexOutsideRangeIsIgnored) {
    DetectionCandidate input[] = {
        make_detection(0.99f, 150), make_detection(0.75f, 12)
    };
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 2, kPokemonClasses, kThreshold, &output));
    EXPECT_EQ(output.category, 12);
    EXPECT_FLOAT_EQ(output.score, 0.75f);
}

TEST(DetectionSelection, NegativeClassIndexIsIgnored) {
    DetectionCandidate input[] = {make_detection(0.99f, -1)};
    SelectedDetection output{};
    EXPECT_FALSE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
}

TEST(DetectionSelection, InvalidConfidenceValuesAreIgnored) {
    DetectionCandidate input[] = {
        make_detection(-0.1f, 1),
        make_detection(1.1f, 2),
        make_detection(std::numeric_limits<float>::quiet_NaN(), 3),
        make_detection(0.65f, 4)
    };
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 4, kPokemonClasses, kThreshold, &output));
    EXPECT_EQ(output.category, 4);
}

TEST(DetectionSelection, CopiesBoundingBoxCoordinatesAsIntegers) {
    DetectionCandidate input[] = {make_detection(0.8f, 3, 10.9f, 20.2f, 100.8f, 120.6f)};
    SelectedDetection output{};
    ASSERT_TRUE(select_best_detection(input, 1, kPokemonClasses, kThreshold, &output));
    EXPECT_EQ(output.box[0], 10);
    EXPECT_EQ(output.box[1], 20);
    EXPECT_EQ(output.box[2], 100);
    EXPECT_EQ(output.box[3], 120);
}

TEST(DetectionSelection, NullOutputReturnsFalse) {
    DetectionCandidate input[] = {make_detection(0.8f, 3)};
    EXPECT_FALSE(select_best_detection(input, 1, kPokemonClasses, kThreshold, nullptr));
}

TEST(DetectionSelection, InvalidClassCountReturnsFalse) {
    DetectionCandidate input[] = {make_detection(0.8f, 0)};
    SelectedDetection output{};
    EXPECT_FALSE(select_best_detection(input, 1, 0, kThreshold, &output));
}

TEST(DetectionSelection, InvalidThresholdReturnsFalse) {
    DetectionCandidate input[] = {make_detection(0.8f, 0)};
    SelectedDetection output{};
    EXPECT_FALSE(select_best_detection(input, 1, kPokemonClasses, 1.5f, &output));
}
