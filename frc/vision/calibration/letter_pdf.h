#ifndef FRC_VISION_CALIBRATION_LETTER_PDF_H_
#define FRC_VISION_CALIBRATION_LETTER_PDF_H_

#include <string>
#include <string_view>

namespace frc::vision {

// One US letter page, drawn in millimeters from its top left corner, x across
// and y down, for printing at 100%.  Vectors, and the standard Helvetica (F1)
// and Helvetica-Bold (F2) fonts, so it needs nothing embedded.
class LetterPdf {
 public:
  static constexpr double kWidthMm = 215.9;
  static constexpr double kHeightMm = 279.4;

  LetterPdf();

  // Fills with gray, 0 black to 1 white, from here on.
  void Gray(double gray);
  void Rect(double x, double y, double width, double height);
  // `words` at (x, y), its baseline; `up` reads bottom to top.
  void Text(std::string_view font, double size, double x, double y,
            std::string_view words, bool up = false);
  // Drawing operators as they are, in millimeters.
  void Append(std::string_view operators);

  // The file.
  std::string Pdf() const;

 private:
  std::string content_;
};

// Roughly how wide `text` is in Helvetica, in ems: for centering.
double HelveticaEms(std::string_view text);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_LETTER_PDF_H_
