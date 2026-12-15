#include "status_file.h"

#include <LittleFS.h>

namespace xrp {

bool writeStatusIfChanged(const std::string& contents) {
  constexpr auto path = "/status.txt";
  // Opening in write mode truncates the file, even on an unchanged boot.
  File existing = LittleFS.open(path, "r");
  if (existing) {
    bool matches = existing.size() == contents.size();
    if (matches) {
      for (unsigned char byte : contents) {
        if (existing.read() != byte) {
          matches = false;
          break;
        }
      }
    }
    existing.close();
    if (matches) return true;
  }

  File output = LittleFS.open(path, "w");
  if (!output) return false;
  size_t written = output.write(
      reinterpret_cast<const uint8_t*>(contents.data()), contents.size());
  output.close();
  return written == contents.size();
}

}  // namespace xrp
