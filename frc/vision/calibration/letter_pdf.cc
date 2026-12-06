#include "frc/vision/calibration/letter_pdf.h"

#include <cctype>
#include <vector>

#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"

namespace frc::vision {
namespace {

// Escapes a string for a PDF literal string.
std::string PdfString(std::string_view text) {
  std::string out;
  for (char c : text) {
    if (c == '(' || c == ')' || c == '\\') out.push_back('\\');
    out.push_back(c);
  }
  return out;
}

}  // namespace

LetterPdf::LetterPdf() {
  // The page is 612 x 792 points, 72 to the inch: millimeters, y down.
  constexpr double kPointsPerMm = 72.0 / 25.4;
  content_ = absl::StrFormat("%.6f 0 0 %.6f 0 %.4f cm\n", kPointsPerMm,
                             -kPointsPerMm, kHeightMm * kPointsPerMm);
}

void LetterPdf::Gray(double gray) {
  absl::StrAppend(&content_, absl::StrFormat("%g g\n", gray));
}

void LetterPdf::Rect(double x, double y, double width, double height) {
  absl::StrAppend(&content_, absl::StrFormat("%.3f %.3f %.3f %.3f re f\n", x,
                                             y, width, height));
}

void LetterPdf::Text(std::string_view font, double size, double x, double y,
                     std::string_view words, bool up) {
  // The text matrix undoes the page's y flip.
  absl::StrAppend(
      &content_,
      absl::StrFormat("BT /%s %.2f Tf %s %.3f %.3f Tm (%s) Tj ET\n", font, size,
                      up ? "0 -1 -1 0" : "1 0 0 -1", x, y, PdfString(words)));
}

void LetterPdf::Append(std::string_view operators) {
  absl::StrAppend(&content_, operators);
}

std::string LetterPdf::Pdf() const {
  // Its objects, then where each starts.
  const std::vector<std::string> objects = {
      "<< /Type /Catalog /Pages 2 0 R >>",
      "<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
      "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 612 792] /Contents 4 0 R "
      "/Resources << /Font << /F1 5 0 R /F2 6 0 R >> >> >>",
      absl::StrCat("<< /Length ", content_.size(), " >>\nstream\n", content_,
                   "endstream"),
      "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
      "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>",
  };
  std::string pdf = "%PDF-1.4\n";
  std::vector<size_t> offsets;
  for (size_t i = 0; i < objects.size(); ++i) {
    offsets.push_back(pdf.size());
    absl::StrAppend(&pdf, i + 1, " 0 obj\n", objects[i], "\nendobj\n");
  }
  const size_t xref = pdf.size();
  absl::StrAppend(&pdf, "xref\n0 ", objects.size() + 1,
                  "\n0000000000 65535 f \n");
  for (size_t offset : offsets) {
    absl::StrAppend(&pdf, absl::StrFormat("%010d 00000 n \n", offset));
  }
  absl::StrAppend(&pdf, "trailer\n<< /Size ", objects.size() + 1,
                  " /Root 1 0 R >>\nstartxref\n", xref, "\n%%EOF\n");
  return pdf;
}

double HelveticaEms(std::string_view text) {
  double ems = 0;
  for (char c : text) {
    ems += c == ' '                                      ? 0.278
           : (c == '.' || c == ',' || c == ':')          ? 0.278
           : std::isdigit(static_cast<unsigned char>(c)) ? 0.556
           : std::isupper(static_cast<unsigned char>(c)) ? 0.667
                                                         : 0.5;
  }
  return ems;
}

}  // namespace frc::vision
