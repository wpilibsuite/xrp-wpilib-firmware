#include "status_file.h"

#include <LittleFS.h>
#include <cassert>
#include <cstdio>

int main() {
  const std::string text = "WiFi Mode: STA\nConnected to café\nIP Address: 10.0.0.1\n";
  assert(xrp::writeStatusIfChanged(text));
  assert(LittleFS.files["/status.txt"] == text && LittleFS.writeOpens == 1);
  assert(xrp::writeStatusIfChanged(text));
  assert(LittleFS.writeOpens == 1);

  for (const auto& stale : {text + "extra", text.substr(0, 10),
                            text.substr(0, text.size() - 2) + "2\n"}) {
    unsigned before = LittleFS.writeOpens;
    LittleFS.files["/status.txt"] = stale;
    assert(xrp::writeStatusIfChanged(text));
    assert(LittleFS.files["/status.txt"] == text && LittleFS.writeOpens == before + 1);
  }

  LittleFS.failWriteOpen = true;
  assert(xrp::writeStatusIfChanged(text));
  assert(!xrp::writeStatusIfChanged("changed"));
  assert(LittleFS.files["/status.txt"] == text);
  LittleFS.failWriteOpen = false;
  testWriteLimit = 3;
  assert(!xrp::writeStatusIfChanged("changed"));
  testWriteLimit = std::string::npos;
  assert(xrp::writeStatusIfChanged("changed"));
  assert(LittleFS.files["/status.txt"] == "changed");
  std::puts("status file tests passed");
}
