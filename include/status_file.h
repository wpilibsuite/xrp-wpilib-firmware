#pragma once

#include <string>

namespace xrp {

// Return true when the USB status file matches the supplied contents.
bool writeStatusIfChanged(const std::string& contents);

}  // namespace xrp
