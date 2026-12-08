// Compiled into each executable when CMake option FREEROUTING_USE_MIMALLOC is ON.
//
// mimalloc-new-delete.h defines the replaceable global operator new / delete on top of mimalloc,
// so every C++ allocation of the router (make_shared, containers) goes to mimalloc on every
// platform. It must be included in exactly one translation unit of the program.

#include <mimalloc-new-delete.h>
#include <mimalloc.h>

#include <cstdio>

namespace freerouting {

/// Allocator description for the startup log, e.g. "mimalloc 3.7.2".
const char* allocatorName() {
  static char name[32] = {0};
  if (name[0] == 0) {
    int v = mi_version();
    if (v >= 10000) {  // mimalloc 3.x: major * 10000 + minor * 100 + patch
      std::snprintf(name, sizeof(name), "mimalloc %d.%d.%d", v / 10000, (v / 100) % 100, v % 100);
    } else {  // mimalloc 2.x: major * 100 + minor * 10 + patch
      std::snprintf(name, sizeof(name), "mimalloc %d.%d.%d", v / 100, (v / 10) % 10, v % 10);
    }
  }
  return name;
}

}  // namespace freerouting
