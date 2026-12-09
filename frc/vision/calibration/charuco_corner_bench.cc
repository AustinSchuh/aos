// How well the ChArUco detector finds the board where the guidance asks for it
// in the corners of a wide lens's image: the kayeton's AR0234 at 1920x1200
// behind the 3.3 mm ACOF10118 (Kannala-Brandt, fitted to AICO's published
// angles), focused from 0.83 m.  Renders each corner target through the lens,
// darkened toward the edges as the lens is (43.5% at its rated image circle's
// edge), blurred more toward the edges, with sensor noise and JPEG, and counts
// what each set of detector settings finds.
//
//   bazel test --config=remote -c opt \
//       //frc/vision/calibration:charuco_corner_bench --test_output=all

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "opencv2/aruco.hpp"
#include "opencv2/aruco/charuco.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/calibration/charuco_detector.h"
#include "frc/vision/calibration/lens_estimate.h"
#include "frc/vision/util/charuco_board.h"

namespace frc::vision::testing {
namespace {

const cv::Size kSize(1920, 1200);
// Rendered at this many samples a side per pixel, averaged down.
constexpr int kSupersample = 2;

CameraLens Acof10118() {
  return CameraLens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 1104, 0, 960, 0, 1104, 600, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.1038, 0.0050, 0, 0),
      .kannala_brandt = true};
}

// Each sample's ray, unit length, row-major over the supersampled image.
std::vector<cv::Vec3d> Rays(const CameraLens &lens) {
  std::vector<cv::Point2d> pixels;
  pixels.reserve(kSize.area() * kSupersample * kSupersample);
  for (int y = 0; y < kSize.height * kSupersample; ++y) {
    for (int x = 0; x < kSize.width * kSupersample; ++x) {
      pixels.emplace_back((x + 0.5) / kSupersample - 0.5,
                          (y + 0.5) / kSupersample - 0.5);
    }
  }
  std::vector<cv::Point2d> normalized;
  cv::fisheye::undistortPoints(pixels, normalized, lens.camera_matrix,
                               lens.dist_coeffs);
  std::vector<cv::Vec3d> rays(normalized.size());
  for (size_t i = 0; i < normalized.size(); ++i) {
    rays[i] = cv::normalize(cv::Vec3d(normalized[i].x, normalized[i].y, 1));
  }
  return rays;
}

struct Look {
  // Grey levels of the board's white and black, and of what's behind it, in
  // the middle of the image.
  double white = 200, black = 35, background = 110;
  // The lens's blur, a standard deviation in pixels, in the middle and at the
  // image's corners.
  double blur_centre = 0.8, blur_corner = 1.6;
  double noise = 2.0;
  int jpeg_quality = 95;
};

// The board at the pose as the camera sees it, 8 bit grey.
cv::Mat Render(const cv::Ptr<cv::aruco::CharucoBoard> &board,
               const BoardSpec &spec, const cv::Mat &board_image,
               const std::vector<cv::Vec3d> &rays, const cv::Vec3d &rvec,
               const cv::Vec3d &tvec, const Look &look, std::mt19937 *random) {
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  const cv::Vec3d n = R * cv::Vec3d(0, 0, 1);
  const double width_m = spec.squares_x * spec.square_length;
  const double height_m = spec.squares_y * spec.square_length;
  // Older OpenCVs put the board's origin at its bottom left, y up; the
  // picture of it is drawn from the top.
#if CV_VERSION_MINOR >= 9
  const std::vector<cv::Point3f> chessboard = board->getChessboardCorners();
#else
  const std::vector<cv::Point3f> chessboard = board->chessboardCorners;
#endif
  const bool y_up = chessboard.front().y > chessboard.back().y;
  const double px_per_m = board_image.cols / width_m;
  const int w = kSize.width * kSupersample, h = kSize.height * kSupersample;
  cv::Mat fine(h, w, CV_32F);
  for (int y = 0; y < h; ++y) {
    float *row = fine.ptr<float>(y);
    for (int x = 0; x < w; ++x) {
      const cv::Vec3d &d = rays[y * w + x];
      double value = look.background;
      const double along = n.dot(d);
      if (std::abs(along) > 1e-9) {
        const double s = n.dot(tvec) / along;
        if (s > 0) {
          const cv::Vec3d on = R.t() * (s * d - tvec);
          const double u = on[0] * px_per_m;
          const double v = (y_up ? height_m - on[1] : on[1]) * px_per_m;
          if (u >= 0 && v >= 0 && u < board_image.cols - 1 &&
              v < board_image.rows - 1) {
            const int iu = static_cast<int>(u), iv = static_cast<int>(v);
            const double fu = u - iu, fv = v - iv;
            const double b =
                (1 - fu) * (1 - fv) * board_image.at<uint8_t>(iv, iu) +
                fu * (1 - fv) * board_image.at<uint8_t>(iv, iu + 1) +
                (1 - fu) * fv * board_image.at<uint8_t>(iv + 1, iu) +
                fu * fv * board_image.at<uint8_t>(iv + 1, iu + 1);
            value = look.black + (look.white - look.black) * b / 255.0;
          }
        }
      }
      row[x] = static_cast<float>(value);
    }
  }
  cv::Mat image;
  cv::resize(fine, image, kSize, 0, 0, cv::INTER_AREA);

  // Blur growing toward the edges: blend a lightly and a heavily blurred
  // copy.  And the lens's falloff: 43.5% at its 1/2.7" image circle's edge,
  // 3.307 mm (1102 px) out, quadratic in the radius.
  cv::Mat sharp, soft;
  cv::GaussianBlur(image, sharp, cv::Size(), look.blur_centre);
  cv::GaussianBlur(image, soft, cv::Size(), look.blur_corner);
  const double corner_r = std::hypot(960.0, 600.0);
  std::normal_distribution<float> noise(0, look.noise);
  cv::Mat out(kSize, CV_8U);
  for (int y = 0; y < kSize.height; ++y) {
    for (int x = 0; x < kSize.width; ++x) {
      const double r = std::hypot(x - 960.0, y - 600.0);
      const double a = std::min(1.0, r / corner_r);
      const double v = (1 - a) * sharp.at<float>(y, x) + a * soft.at<float>(y, x);
      const double falloff = 1.0 - (1.0 - 0.435) * (r / 1102.0) * (r / 1102.0);
      out.at<uint8_t>(y, x) = cv::saturate_cast<uint8_t>(
          v * std::max(0.2, falloff) + noise(*random));
    }
  }
  std::vector<uint8_t> jpeg;
  cv::imencode(".jpg", out, jpeg, {cv::IMWRITE_JPEG_QUALITY, look.jpeg_quality});
  return cv::imdecode(jpeg, cv::IMREAD_GRAYSCALE);
}

struct Settings {
  std::string name;
  double min_perimeter_rate = 0.03;
  double polygonal_accuracy = 0.03;
  int thresh_step = 10;
  bool refine = false;
  double upscale = 1.0;
};

struct Found {
  int markers = 0;
  int corners = 0;
};

Found Detect(const cv::Ptr<cv::aruco::CharucoBoard> &board,
             const cv::Mat &image, const Settings &settings,
             cv::Mat *overlay = nullptr) {
  cv::Mat input = image;
  if (settings.upscale != 1.0) {
    cv::resize(image, input, cv::Size(), settings.upscale, settings.upscale,
               cv::INTER_LINEAR);
  }
  cv::Ptr<cv::aruco::DetectorParameters> parameters =
      cv::makePtr<cv::aruco::DetectorParameters>();
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_CONTOUR;
  parameters->minMarkerPerimeterRate = settings.min_perimeter_rate;
  parameters->polygonalApproxAccuracyRate = settings.polygonal_accuracy;
  parameters->adaptiveThreshWinSizeStep = settings.thresh_step;
#if CV_VERSION_MINOR >= 9
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::makePtr<cv::aruco::Dictionary>(board->getDictionary());
#else
  const cv::Ptr<cv::aruco::Dictionary> dictionary = board->dictionary;
#endif
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners, rejected;
  cv::aruco::detectMarkers(input, dictionary, corners, ids, parameters,
                           rejected);
  if (settings.refine && !ids.empty()) {
    cv::aruco::refineDetectedMarkers(input, board, corners, ids, rejected);
  }
  Found found{.markers = static_cast<int>(ids.size())};
  if (ids.empty()) return found;
  std::vector<cv::Point2f> charuco;
  std::vector<int> charuco_ids;
  cv::aruco::interpolateCornersCharuco(corners, ids, input, board, charuco,
                                       charuco_ids);
  found.corners = charuco_ids.size();
  if (overlay != nullptr) {
    cv::cvtColor(input, *overlay, cv::COLOR_GRAY2BGR);
    for (const auto &r : rejected) {
      std::vector<cv::Point> poly(r.begin(), r.end());
      cv::polylines(*overlay, poly, true, cv::Scalar(0, 0, 255), 1);
    }
    cv::aruco::drawDetectedMarkers(*overlay, corners, ids,
                                   cv::Scalar(0, 255, 0));
    if (!charuco_ids.empty()) {
      cv::aruco::drawDetectedCornersCharuco(*overlay, charuco, charuco_ids,
                                            cv::Scalar(255, 0, 0));
    }
  }
  return found;
}

std::vector<Settings> AllSettings() {
  return {
      {.name = "today"},
      {.name = "today + refine from the board", .refine = true},
      {.name = "finer thresholds + refine", .thresh_step = 4, .refine = true},
      {.name = "smaller, looser + refine",
       .min_perimeter_rate = 0.01,
       .polygonal_accuracy = 0.05,
       .refine = true},
      {.name = "smaller markers", .min_perimeter_rate = 0.01},
      {.name = "+ looser polygons",
       .min_perimeter_rate = 0.01,
       .polygonal_accuracy = 0.05},
      {.name = "+ finer thresholds",
       .min_perimeter_rate = 0.01,
       .polygonal_accuracy = 0.05,
       .thresh_step = 4},
      {.name = "+ refine from the board",
       .min_perimeter_rate = 0.01,
       .polygonal_accuracy = 0.05,
       .thresh_step = 4,
       .refine = true},
      {.name = "today, 2x upscaled", .upscale = 2.0},
      {.name = "all, 2x upscaled",
       .min_perimeter_rate = 0.01,
       .polygonal_accuracy = 0.05,
       .thresh_step = 4,
       .refine = true,
       .upscale = 2.0},
  };
}

TEST(CharucoCornerBench, FindsTheBoardInTheCorners) {
  const BoardSpec spec;
  const cv::Ptr<cv::aruco::CharucoBoard> board = MakeCharucoBoard(spec);
  cv::Mat board_image;
  // 10 pixels a millimetre.
  const cv::Size board_size(
      static_cast<int>(spec.squares_x * spec.square_length * 1e4),
      static_cast<int>(spec.squares_y * spec.square_length * 1e4));
#if CV_VERSION_MINOR >= 9
  board->generateImage(board_size, board_image, 0, 1);
#else
  board->draw(board_size, board_image, 0, 1);
#endif
  const CameraLens lens = Acof10118();
  const std::vector<cv::Vec3d> rays = Rays(lens);
  LensEstimate estimate(lens, kSize);

  // The guidance's corner targets, as in lens_estimate_test, and one in the
  // middle to check the rendering.
  std::vector<cv::Point2f> middle;
  for (float x = 480; x <= 1440; x += 240) middle.emplace_back(x, 600);
  for (float y = 360; y <= 840; y += 240) middle.emplace_back(960, y);
  std::mt19937 random(4);
  std::vector<BoardTarget> targets;
  for (int i = 0; i < 200 && targets.size() < 24; ++i) {
    const std::optional<BoardTarget> target =
        NextTarget(estimate, spec, middle, 20, &random, 0.83);
    if (!target.has_value()) continue;
    cv::Point2f centre(0, 0);
    for (const cv::Point2f &p : target->outline) centre += p * 0.25f;
    if (std::abs(centre.x - 960) < 500 || std::abs(centre.y - 600) < 250) {
      continue;
    }
    targets.push_back(*target);
  }
  ASSERT_GE(targets.size(), 10u);

  const std::vector<Settings> all = AllSettings();


  for (const Look &look :
       {Look{}, Look{.blur_centre = 1.2, .blur_corner = 2.4, .noise = 3.0}}) {
    std::cout << "\nBlur " << look.blur_centre << " to " << look.blur_corner
              << " px, noise " << look.noise << ", " << targets.size()
              << " corner targets:\n";
    std::vector<cv::Mat> images;
    std::vector<int> squares;
    std::mt19937 noise(1);
    for (const BoardTarget &target : targets) {
      images.push_back(Render(board, spec, board_image, rays, target.rvec,
                              target.tvec, look, &noise));
    }
    for (const Settings &settings : all) {
      int usable = 0, markers = 0, corners = 0;
      for (const cv::Mat &image : images) {
        const Found found = Detect(board, image, settings);
        markers += found.markers;
        corners += found.corners;
        if (found.corners >= kMinCharucoCorners) ++usable;
      }
      const int n = images.size();
      std::cout << "  " << settings.name << ": " << usable << "/" << n
                << " usable, markers " << markers / static_cast<double>(n)
                << " of " << (spec.squares_x * spec.squares_y) / 2
                << ", corners "
                << corners / static_cast<double>(n) << " of "
                << (spec.squares_x - 1) * (spec.squares_y - 1) << "\n";
    }
  }
  // A frame of each to look at.
  cv::imwrite(::testing::TempDir() + "/corner_target.png",
              Render(board, spec, board_image, rays, targets[0].rvec,
                     targets[0].tvec, Look{}, &random));
}

// The same on real frames, from the directory in CORNER_IMAGES (JPEGs), if
// set: bazel run it.
TEST(CharucoCornerBench, RealFrames) {
  const char *directory = std::getenv("CORNER_IMAGES");
  if (directory == nullptr) GTEST_SKIP() << "No CORNER_IMAGES";
  const cv::Ptr<cv::aruco::CharucoBoard> board = MakeCharucoBoard(BoardSpec());
  std::vector<cv::String> files;
  cv::glob(std::string(directory) + "/*.*", files, true);
  ASSERT_FALSE(files.empty());
  std::vector<cv::Mat> images;
  for (const cv::String &file : files) {
    images.push_back(cv::imread(file, cv::IMREAD_GRAYSCALE));
  }
  if (const char *out = std::getenv("CORNER_OUT"); out != nullptr) {
    Settings best = AllSettings().back();
    for (const Settings &s : AllSettings()) {
      if (s.name == "+ refine from the board") best = s;
    }
    for (size_t i = 0; i < images.size(); ++i) {
      cv::Mat overlay;
      const Found found = Detect(board, images[i], best, &overlay);
      const CharucoDetection d = DetectCharuco(board, images[i], Acof10118());
      cv::aruco::drawDetectedCornersCharuco(overlay, d.corners, d.ids,
                                            cv::Scalar(0, 255, 255));
      cv::imwrite(std::string(out) + "/overlay_" + std::to_string(i) + ".png",
                  overlay);
      std::cout << "  DetectCharuco " << i << ": " << d.ids.size()
                << " corners\n";
      // Just the corners found, to see they're on the board's.
      cv::Mat clean;
      cv::cvtColor(images[i], clean, cv::COLOR_GRAY2BGR);
      for (const cv::Point2f &p : d.corners) {
        cv::drawMarker(clean, p, cv::Scalar(0, 255, 255), cv::MARKER_CROSS, 7, 1);
      }
      cv::imwrite(std::string(out) + "/clean_" + std::to_string(i) + ".png",
                  clean);
      std::cout << "  overlay_" << i << ": " << found.markers << " markers, "
                << found.corners << " corners\n";
    }
  }
  {
    std::vector<int> corners;
    int usable = 0;
    const auto start = std::chrono::steady_clock::now();
    for (const cv::Mat &image : images) {
      const CharucoDetection d = DetectCharuco(board, image, Acof10118());
      corners.push_back(d.ids.size());
      if (static_cast<int>(d.ids.size()) >= kMinCharucoCorners) ++usable;
    }
    std::sort(corners.begin(), corners.end());
    std::cout << "  DetectCharuco: " << usable << "/" << images.size()
              << " usable; corners min " << corners.front() << " median "
              << corners[corners.size() / 2] << "; "
              << std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - start)
                         .count() /
                     images.size()
              << " ms a frame\n";
  }
  for (const Settings &settings : AllSettings()) {
    std::vector<int> markers, corners;
    int usable = 0;
    const auto start = std::chrono::steady_clock::now();
    for (const cv::Mat &image : images) {
      const Found found = Detect(board, image, settings);
      markers.push_back(found.markers);
      corners.push_back(found.corners);
      if (found.corners >= kMinCharucoCorners) ++usable;
    }
    std::sort(markers.begin(), markers.end());
    std::sort(corners.begin(), corners.end());
    std::cout << "  " << settings.name << ": " << usable << "/" << images.size()
              << " usable; markers min " << markers.front() << " median "
              << markers[markers.size() / 2] << "; corners min "
              << corners.front() << " median " << corners[corners.size() / 2]
              << "; "
              << std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - start)
                         .count() /
                     images.size()
              << " ms a frame\n";
  }
}

}  // namespace
}  // namespace frc::vision::testing
