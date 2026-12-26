#ifndef FRC_VISION_CALIBRATION_LETTER_PDF_H_
#define FRC_VISION_CALIBRATION_LETTER_PDF_H_

#include <span>
#include <string>
#include <string_view>

namespace frc::vision {

// Draws a US letter page as a PDF, to print at 100%.
//
// Places and sizes are in millimeters, from the top left corner of the page,
// with x to the right and y down.
//
// It only has vector graphics, and the standard Helvetica (F1) and
// Helvetica-Bold (F2) fonts, so nothing has to be embedded in the file.
class LetterPdf {
 public:
  static constexpr double kWidthMm = 215.9;
  static constexpr double kHeightMm = 279.4;

  LetterPdf();

  // Sets the gray that everything after this is filled with.  0 is black, and 1
  // is white.
  void Gray(double gray);
  void Rect(double x, double y, double width, double height);
  // Draws `words` in `font`, which is "F1" or "F2".  (x, y) is where the text
  // starts, on its baseline.  If `up` is true, it reads from bottom to top.
  void Text(std::string_view font, double size, double x, double y,
            std::string_view words, bool up = false);
  // Adds PDF drawing operators to the page as they are.  Their units are
  // millimeters too.
  void Append(std::string_view operators);

  // Returns a PDF file with only this page.
  std::string Pdf() const;
  // Returns a PDF file with `pages`, in order.
  static std::string Pdf(std::span<const LetterPdf> pages);

 private:
  std::string content_;
};

// Returns roughly how wide `text` is in Helvetica, as a multiple of the font
// size.  This is for centering text.
double HelveticaEms(std::string_view text);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_LETTER_PDF_H_
