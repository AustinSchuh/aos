#ifndef FRC_VISION_CALIBRATION_APRILTAG_SHEET_H_
#define FRC_VISION_CALIBRATION_APRILTAG_SHEET_H_

#include <array>
#include <cstdint>
#include <string>

namespace frc::vision {

// AprilTags to print: one 36h11 tag on a US letter sheet, at the FRC field's
// size, for the Exposure tab and anything else that wants a tag to look at.
//
// Lengths are millimeters on the sheet, from its top left corner.
namespace apriltag_sheet {
// 36h11's tags are 0 to 586.
inline constexpr int kTags = 587;
// The black square, outside edge to outside edge: 6.5 in, as on the field.
inline constexpr double kBlackMm = 165.1;
// It's 8 cells across; the white margin around it is one more.
inline constexpr double kCellMm = kBlackMm / 8;
inline constexpr double kBlackXMm = 25.4;
inline constexpr double kBlackYMm = 25.4;
}  // namespace apriltag_sheet

// Tag `id`'s cells, 10 x 10 with its white margin: 255 white, 0 black.
std::array<std::array<uint8_t, 10>, 10> Tag36h11Cells(int id);

// Tag `id`'s sheet, as a one page US letter PDF to print at 100%.
std::string AprilTagSheetPdf(int id);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_APRILTAG_SHEET_H_
