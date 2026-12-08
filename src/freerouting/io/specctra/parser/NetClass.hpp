#pragma once
// Port of app.freerouting.io.specctra.parser.NetClass

#include "freerouting/io/specctra/parser/Circuit.hpp"
#include "freerouting/io/specctra/parser/Rule.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"

#include <list>
#include <optional>
#include <string>

namespace freerouting::io::specctra::parser {

/// Contains the information of a Specctra class scope.
class NetClass {
 public:
  struct ClassClass {
    std::list<std::string> classNames;
    std::list<RulePtr> rules;
    std::list<Rule::LayerRule> layerRules;
  };

  std::string name;
  /// nullopt where Java holds null.
  std::optional<std::string> traceClearanceClass;
  std::list<std::string> netList;
  std::list<RulePtr> rules;
  std::list<Rule::LayerRule> layerRules;
  std::list<std::string> useVia;
  std::list<std::string> useLayer;
  std::optional<std::string> viaRule;
  bool shoveFixed = false;
  bool pullTight = true;
  double minTraceLength = 0;
  double maxTraceLength = 0;
  std::optional<Circuit::ReadScopeResult> circuit;

  /// nullopt where Java returns null.
  static std::optional<NetClass> readScope(IJFlexScanner& scanner);
  static std::optional<ClassClass> readClassClassScope(IJFlexScanner& scanner);
};

}  // namespace freerouting::io::specctra::parser
