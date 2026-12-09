#include "frc/vision/util/charuco_board.h"

#include <cmath>
#include <utility>

#include "absl/log/absl_check.h"
#include "absl/strings/str_cat.h"

namespace frc::vision {
namespace {

using calibration::ArucoDictionary;

struct Dictionary {
  ArucoDictionary dictionary;
  // OpenCV's predefined dictionary, as getPredefinedDictionary takes it.
  int id;
  // How many markers it has.
  int size;
};

constexpr Dictionary kDictionaries[] = {
    {ArucoDictionary::DICT_4X4_50, cv::aruco::DICT_4X4_50, 50},
    {ArucoDictionary::DICT_4X4_100, cv::aruco::DICT_4X4_100, 100},
    {ArucoDictionary::DICT_4X4_250, cv::aruco::DICT_4X4_250, 250},
    {ArucoDictionary::DICT_4X4_1000, cv::aruco::DICT_4X4_1000, 1000},
    {ArucoDictionary::DICT_5X5_50, cv::aruco::DICT_5X5_50, 50},
    {ArucoDictionary::DICT_5X5_100, cv::aruco::DICT_5X5_100, 100},
    {ArucoDictionary::DICT_5X5_250, cv::aruco::DICT_5X5_250, 250},
    {ArucoDictionary::DICT_5X5_1000, cv::aruco::DICT_5X5_1000, 1000},
    {ArucoDictionary::DICT_6X6_50, cv::aruco::DICT_6X6_50, 50},
    {ArucoDictionary::DICT_6X6_100, cv::aruco::DICT_6X6_100, 100},
    {ArucoDictionary::DICT_6X6_250, cv::aruco::DICT_6X6_250, 250},
    {ArucoDictionary::DICT_6X6_1000, cv::aruco::DICT_6X6_1000, 1000},
    {ArucoDictionary::DICT_7X7_50, cv::aruco::DICT_7X7_50, 50},
    {ArucoDictionary::DICT_7X7_100, cv::aruco::DICT_7X7_100, 100},
    {ArucoDictionary::DICT_7X7_250, cv::aruco::DICT_7X7_250, 250},
    {ArucoDictionary::DICT_7X7_1000, cv::aruco::DICT_7X7_1000, 1000},
    {ArucoDictionary::DICT_ARUCO_ORIGINAL, cv::aruco::DICT_ARUCO_ORIGINAL,
     1024},
};

// OpenCV's, or nullptr for UNKNOWN, or a value that isn't one.
const Dictionary *FindDictionary(ArucoDictionary dictionary) {
  for (const Dictionary &known : kDictionaries) {
    if (known.dictionary == dictionary) {
      return &known;
    }
  }
  return nullptr;
}

}  // namespace

std::ostream &calibration::operator<<(std::ostream &os,
                                      const BoardSpecT &spec) {
  return os << spec.squares_x << "x" << spec.squares_y << " ChArUco, "
            << spec.square_length * 1000.0 << " mm squares, "
            << spec.marker_length * 1000.0 << " mm markers, "
            << EnumNameArucoDictionary(spec.dictionary);
}

std::vector<NamedBoard> BoardPresets() {
  return {
      {"14x9 DICT_5X5_100 (calib.io 600x400 mm)",
       {.squares_x = 14,
        .squares_y = 9,
        .square_length = 0.04,
        .marker_length = 0.03,
        .dictionary = ArucoDictionary::DICT_5X5_100}},
      {"20-inch 15x15",
       {.squares_x = 15,
        .squares_y = 15,
        .square_length = 0.03,
        .marker_length = 0.022,
        .dictionary = ArucoDictionary::DICT_4X4_250}},
      {"Large, coarse 12x9",
       {.squares_x = 12,
        .squares_y = 9,
        .square_length = 0.06,
        .marker_length = 0.04666,
        .dictionary = ArucoDictionary::DICT_5X5_250}},
      {"Large, fine 25x18",
       {.squares_x = 25,
        .squares_y = 18,
        .square_length = 0.03,
        .marker_length = 0.0233,
        .dictionary = ArucoDictionary::DICT_5X5_250}},
      {"Coarse 7x5",
       {.squares_x = 7,
        .squares_y = 5,
        .square_length = 0.04,
        .marker_length = 0.025,
        .dictionary = ArucoDictionary::DICT_5X5_100}},
  };
}

calibration::BoardSpecT DefaultBoard() { return BoardPresets()[0].spec; }

aos::Status ValidateBoardSpec(const calibration::BoardSpecT &spec) {
  if (spec.squares_x < 3 || spec.squares_y < 3) {
    return aos::MakeError(
        absl::StrCat("A board needs at least 3x3 squares, not ", spec.squares_x,
                     "x", spec.squares_y));
  }
  if (!std::isfinite(spec.square_length) || spec.square_length <= 0.0) {
    return aos::MakeError(absl::StrCat("A square must be bigger than 0 m, not ",
                                       spec.square_length, " m"));
  }
  if (!std::isfinite(spec.marker_length) || spec.marker_length <= 0.0 ||
      spec.marker_length >= spec.square_length) {
    return aos::MakeError(absl::StrCat(
        "A marker must be bigger than 0 m and smaller than its square (",
        spec.square_length, " m), not ", spec.marker_length, " m"));
  }
  const Dictionary *const dictionary = FindDictionary(spec.dictionary);
  if (dictionary == nullptr) {
    return aos::MakeError("A board needs its markers' ArUco dictionary");
  }
  // Half the squares are white, and each white square holds a marker.
  const int markers = spec.squares_x * spec.squares_y / 2;
  if (markers > dictionary->size) {
    return aos::MakeError(
        absl::StrCat("A ", spec.squares_x, "x", spec.squares_y, " board needs ",
                     markers, " markers, more than ",
                     calibration::EnumNameArucoDictionary(spec.dictionary),
                     "'s ", dictionary->size));
  }
  return aos::Ok();
}

cv::Ptr<cv::aruco::CharucoBoard> MakeCharucoBoard(
    const calibration::BoardSpecT &spec) {
  const aos::Status valid = ValidateBoardSpec(spec);
  ABSL_CHECK(valid.has_value()) << valid;
  const int id = FindDictionary(spec.dictionary)->id;
#if CV_VERSION_MINOR >= 9
  return cv::makePtr<cv::aruco::CharucoBoard>(
      cv::Size(spec.squares_x, spec.squares_y), spec.square_length,
      spec.marker_length, cv::aruco::getPredefinedDictionary(id));
#else
  return cv::aruco::CharucoBoard::create(
      spec.squares_x, spec.squares_y, spec.square_length, spec.marker_length,
      cv::aruco::getPredefinedDictionary(id));
#endif
}

}  // namespace frc::vision
