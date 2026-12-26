#ifndef FRC_VISION_CALIBRATION_APRILTAG_SHEET_H_
#define FRC_VISION_CALIBRATION_APRILTAG_SHEET_H_

#include <array>
#include <cstdint>
#include <string>

namespace frc::vision {

// A printable AprilTag, one 36h11 tag on a US letter sheet.  It's the same size
// as the tags on the FRC field.  The Exposure tab measures these.
//
// Lengths are in millimeters on the sheet, from its top left corner.
namespace apriltag_sheet {
// The 36h11 family has ids 0 to 586.
inline constexpr int kTags = 587;
// The width of the black square, between its outside edges.  This is 6.5
// inches.
inline constexpr double kBlackMm = 165.1;
// The black square is 8 cells wide.  The white margin around it is one more
// cell on each side.
inline constexpr double kCellMm = kBlackMm / 8;
// Where the top left corner of the black square is.
inline constexpr double kBlackXMm = 25.4;
inline constexpr double kBlackYMm = 25.4;
}  // namespace apriltag_sheet

// Returns the colors of tag `id`'s cells, including its white margin.  255 is
// white and 0 is black.
std::array<std::array<uint8_t, 10>, 10> Tag36h11Cells(int id);

// Returns a one page US letter PDF of tag `id`, to print at 100%.
std::string AprilTagSheetPdf(int id);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_APRILTAG_SHEET_H_
