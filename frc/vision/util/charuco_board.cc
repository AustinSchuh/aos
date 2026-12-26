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

cv::Ptr<cv::aruco::Dictionary> PredefinedDictionary(int id) {
#if CV_VERSION_MINOR >= 9
  return cv::makePtr<cv::aruco::Dictionary>(
      cv::aruco::getPredefinedDictionary(id));
#else
  return cv::aruco::getPredefinedDictionary(id);
#endif
}

std::vector<cv::Point3f> ChessboardCorners(
    const calibration::BoardSpecT &spec) {
  std::vector<cv::Point3f> corners;
  for (int y = 1; y < spec.squares_y; ++y) {
    for (int x = 1; x < spec.squares_x; ++x) {
      corners.emplace_back(x * spec.square_length, y * spec.square_length, 0);
    }
  }
  return corners;
}

cv::Ptr<cv::aruco::Dictionary> BoardDictionary(
    const calibration::BoardSpecT &spec) {
  const Dictionary *const dictionary = FindDictionary(spec.dictionary);
  ABSL_CHECK(dictionary != nullptr) << ": No dictionary for a " << spec;
  return PredefinedDictionary(dictionary->id);
}

std::vector<BoardMarker> BoardMarkers(const calibration::BoardSpecT &spec) {
  const cv::Ptr<cv::aruco::CharucoBoard> board = MakeCharucoBoard(spec);
#if CV_VERSION_MINOR >= 9
  const std::vector<int> ids = board->getIds();
  const std::vector<std::vector<cv::Point3f>> corners = board->getObjPoints();
#else
  const std::vector<int> &ids = board->ids;
  const std::vector<std::vector<cv::Point3f>> &corners = board->objPoints;
#endif
  std::vector<BoardMarker> markers;
  for (size_t i = 0; i < ids.size(); ++i) {
    BoardMarker marker{.id = ids[i], .corners = {}};
    std::copy_n(corners[i].begin(), 4, marker.corners.begin());
    markers.push_back(marker);
  }
  return markers;
}

cv::Mat DrawBoard(const calibration::BoardSpecT &spec, int square_px) {
  const cv::Ptr<cv::aruco::CharucoBoard> board = MakeCharucoBoard(spec);
  const cv::Size size = board->getChessboardSize() * square_px;
  cv::Mat print;
#if CV_VERSION_MINOR >= 9
  board->generateImage(size, print, 0, 1);
#else
  board->draw(size, print, 0, 1);
#endif
  return print;
}

}  // namespace frc::vision
