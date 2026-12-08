#include "freerouting/io/specctra/parser/Plane.hpp"

#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

bool Plane::readScope(ReadScopeParameter& scopeParameter) const {
  bool skipWindowScopes = scopeParameter.hostCad && javaEqualsIgnoreCase("allegro", *scopeParameter.hostCad);
  Token nextToken = scopeParameter.scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Plane.read_scope: String expected at '" + scopeParameter.scanner.getScopeIdentifier() + "'");
    return false;
  }
  std::string netName = nextToken.string();
  scopeParameter.scanner.setScopeIdentifier(netName);
  std::optional<Shape::ReadAreaScopeResult> conductionArea =
      Shape::readAreaScope(scopeParameter.scanner, scopeParameter.layerStructure.get(), skipWindowScopes);
  scopeParameter.planeList.push_back(ReadScopeParameter::PlaneInfo{std::move(conductionArea), netName});

  return true;
}

}  // namespace freerouting::io::specctra::parser
