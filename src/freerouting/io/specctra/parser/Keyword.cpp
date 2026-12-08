#include "freerouting/io/specctra/parser/Keyword.hpp"

#include "freerouting/io/specctra/parser/Component.hpp"
#include "freerouting/io/specctra/parser/Library.hpp"
#include "freerouting/io/specctra/parser/Network.hpp"
#include "freerouting/io/specctra/parser/Parser.hpp"
#include "freerouting/io/specctra/parser/PartLibrary.hpp"
#include "freerouting/io/specctra/parser/PlaceControl.hpp"
#include "freerouting/io/specctra/parser/Placement.hpp"
#include "freerouting/io/specctra/parser/Plane.hpp"
#include "freerouting/io/specctra/parser/Resolution.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/io/specctra/parser/Structure.hpp"
#include "freerouting/io/specctra/parser/Token.hpp"
#include "freerouting/io/specctra/parser/Wiring.hpp"
#include "freerouting/java_string.hpp"

namespace freerouting::io::specctra::parser {

// The keyword singletons live for the whole program (never deleted), like the Java constants.
// Scope keywords are the instance() singletons of their classes.
const Keyword* const Keyword::ABSOLUTE = new Keyword("absolute");
const Keyword* const Keyword::ACTIVE = new Keyword("active");
const Keyword* const Keyword::AGAINST_PREFERRED_DIRECTION_TRACE_COSTS = new Keyword("against_preferred_direction_trace_costs");
const Keyword* const Keyword::ATTACH = new Keyword("attach");
const Keyword* const Keyword::AUTOROUTE = new Keyword("autoroute");
const Keyword* const Keyword::AUTOROUTE_SETTINGS = new Keyword("autoroute_settings");
const Keyword* const Keyword::BACK = new Keyword("back");
const Keyword* const Keyword::BOUNDARY = new Keyword("boundary");
const Keyword* const Keyword::CHAMFER = new Keyword("chamfer");
const Keyword* const Keyword::CIRCUIT = new Keyword("circuit");
const Keyword* const Keyword::CIRCLE = new Keyword("circle");
const Keyword* const Keyword::CLASS = new Keyword("class");
const Keyword* const Keyword::CLASS_CLASS = new Keyword("class_class");
const Keyword* const Keyword::CLASSES = new Keyword("classes");
const ScopeKeyword* const Keyword::COMPONENT_SCOPE = &Component::instance();
const Keyword* const Keyword::CONSTANT = new Keyword("constant");
const Keyword* const Keyword::CONTROL = new Keyword("control");
const Keyword* const Keyword::CORNER_STYLE = new Keyword("corner_style");
const Keyword* const Keyword::CLEARANCE = new Keyword("clearance");
const Keyword* const Keyword::CLEARANCE_CLASS = new Keyword("clearance_class");
const Keyword* const Keyword::CLOSED_BRACKET = new Keyword(")");
const Keyword* const Keyword::DIFF_PAIR = new Keyword("diff_pair");
const Keyword* const Keyword::DIFF_PAIR_SKEW = new Keyword("diff_pair_skew");
const Keyword* const Keyword::FANOUT = new Keyword("fanout");
const Keyword* const Keyword::FILLET = new Keyword("fillet");
const Keyword* const Keyword::FLIP_STYLE = new Keyword("flip_style");
const Keyword* const Keyword::FIX = new Keyword("fix");
const Keyword* const Keyword::FORTYFIVE_DEGREE = new Keyword("fortyfive_degree");
const Keyword* const Keyword::FROMTO = new Keyword("fromto");
const Keyword* const Keyword::FRONT = new Keyword("front");
const Keyword* const Keyword::GENERATED_BY_FREEROUTING = new Keyword("generated_by_freerouting");
const Keyword* const Keyword::HORIZONTAL = new Keyword("horizontal");
const Keyword* const Keyword::HOST_CAD = new Keyword("host_cad");
const Keyword* const Keyword::HOST_VERSION = new Keyword("host_version");
const Keyword* const Keyword::IMAGE = new Keyword("image");
const Keyword* const Keyword::JUMPER = new Keyword("jumper");
const Keyword* const Keyword::KEEPOUT = new Keyword("keepout");
const Keyword* const Keyword::LAYER = new Keyword("layer");
const Keyword* const Keyword::LAYER_RULE = new Keyword("layer_rule");
const Keyword* const Keyword::LENGTH = new Keyword("length");
const Keyword* const Keyword::LENGTH_AMPLITUDE = new Keyword("length_amplitude");
const Keyword* const Keyword::LENGTH_GAP = new Keyword("length_gap");
const ScopeKeyword* const Keyword::LIBRARY_SCOPE = &Library::instance();
const Keyword* const Keyword::LOCK_TYPE = new Keyword("lock_type");
const Keyword* const Keyword::LOGICAL_PART = new Keyword("logical_part");
const Keyword* const Keyword::LOGICAL_PART_MAPPING = new Keyword("logical_part_mapping");
const Keyword* const Keyword::MEANDER_PATTERN = new Keyword("meander_pattern");
const Keyword* const Keyword::NET = new Keyword("net");
const Keyword* const Keyword::NETWORK_OUT = new Keyword("network_out");
const ScopeKeyword* const Keyword::NETWORK_SCOPE = &Network::instance();
const Keyword* const Keyword::NINETY_DEGREE = new Keyword("ninety_degree");
const Keyword* const Keyword::NONE = new Keyword("none");
const Keyword* const Keyword::NORMAL = new Keyword("normal");
const Keyword* const Keyword::OFF = new Keyword("off");
const Keyword* const Keyword::ON = new Keyword("on");
const Keyword* const Keyword::OPEN_BRACKET = new Keyword("(");
const Keyword* const Keyword::ORDER = new Keyword("order");
const Keyword* const Keyword::OUTLINE = new Keyword("outline");
const Keyword* const Keyword::PADSTACK = new Keyword("padstack");
const ScopeKeyword* const Keyword::PART_LIBRARY_SCOPE = &PartLibrary::instance();
const ScopeKeyword* const Keyword::PARSER_SCOPE = &Parser::instance();
const Keyword* const Keyword::PATTERN_TYPE = new Keyword("pattern_type");
const ScopeKeyword* const Keyword::PCB_SCOPE = new ScopeKeyword("pcb");
const Keyword* const Keyword::PIN = new Keyword("pin");
const Keyword* const Keyword::PINS = new Keyword("pins");
const Keyword* const Keyword::PLACE = new Keyword("place");
const ScopeKeyword* const Keyword::PLACE_CONTROL = &PlaceControl::instance();
const Keyword* const Keyword::PLACE_KEEPOUT = new Keyword("place_keepout");
const ScopeKeyword* const Keyword::PLACEMENT_SCOPE = &Placement::instance();
const ScopeKeyword* const Keyword::PLANE_SCOPE = &Plane::instance();
const Keyword* const Keyword::PLANE_VIA_COSTS = new Keyword("plane_via_costs");
const Keyword* const Keyword::PREFERRED_DIRECTION = new Keyword("preferred_direction");
const Keyword* const Keyword::PREFERRED_DIRECTION_TRACE_COSTS = new Keyword("preferred_direction_trace_costs");
const Keyword* const Keyword::SNAP_ANGLE = new Keyword("snap_angle");
const Keyword* const Keyword::POLYGON = new Keyword("polygon");
const Keyword* const Keyword::PN = new Keyword("PN");
const Keyword* const Keyword::POLYGON_PATH = new Keyword("polygon_path");
const Keyword* const Keyword::POLYLINE_PATH = new Keyword("polyline_path");
const Keyword* const Keyword::POSITION = new Keyword("position");
const Keyword* const Keyword::POSTROUTE = new Keyword("postroute");
const Keyword* const Keyword::POWER = new Keyword("power");
const Keyword* const Keyword::PROPERTY = new Keyword("property");
const Keyword* const Keyword::PULL_TIGHT = new Keyword("pull_tight");
const Keyword* const Keyword::RADIUS = new Keyword("radius");
const Keyword* const Keyword::RECTANGLE = new Keyword("rectangle");
const ScopeKeyword* const Keyword::RESOLUTION_SCOPE = &Resolution::instance();
const Keyword* const Keyword::ROTATE = new Keyword("rotate");
const Keyword* const Keyword::ROTATE_FIRST = new Keyword("rotate_first");
const Keyword* const Keyword::ROUTES = new Keyword("routes");
const Keyword* const Keyword::RULE = new Keyword("rule");
const Keyword* const Keyword::RULES = new Keyword("rules");
const Keyword* const Keyword::SESSION = new Keyword("session");
const Keyword* const Keyword::SHAPE = new Keyword("shape");
const Keyword* const Keyword::SHOVE_FIXED = new Keyword("shove_fixed");
const Keyword* const Keyword::SIDE = new Keyword("side");
const Keyword* const Keyword::SIGNAL = new Keyword("signal");
const Keyword* const Keyword::SINGLE_SIDED = new Keyword("single_sided");
const Keyword* const Keyword::SPARE = new Keyword("spare");
const Keyword* const Keyword::START_PASS_NO = new Keyword("start_pass_no");
const Keyword* const Keyword::START_RIPUP_COSTS = new Keyword("start_ripup_costs");
const Keyword* const Keyword::STRING_QUOTE = new Keyword("string_quote");
const ScopeKeyword* const Keyword::STRUCTURE_SCOPE = &Structure::instance();
const Keyword* const Keyword::TYPE = new Keyword("type");
const Keyword* const Keyword::USE_LAYER = new Keyword("use_layer");
const Keyword* const Keyword::USE_NET = new Keyword("use_net");
const Keyword* const Keyword::USE_VIA = new Keyword("use_via");
const Keyword* const Keyword::VERTICAL = new Keyword("vertical");
const Keyword* const Keyword::VIA = new Keyword("via");
const Keyword* const Keyword::VIAS = new Keyword("vias");
const Keyword* const Keyword::VIA_AT_SMD = new Keyword("via_at_smd");
const Keyword* const Keyword::VIA_COSTS = new Keyword("via_costs");
const Keyword* const Keyword::VIA_KEEPOUT = new Keyword("via_keepout");
const Keyword* const Keyword::VIA_RULE = new Keyword("via_rule");
const Keyword* const Keyword::WIDTH = new Keyword("width");
const Keyword* const Keyword::WINDOW = new Keyword("window");
const Keyword* const Keyword::WIRE = new Keyword("wire");
const Keyword* const Keyword::WIRE_KEEPOUT = new Keyword("wire_keepout");
const ScopeKeyword* const Keyword::WIRING_SCOPE = &Wiring::instance();
const Keyword* const Keyword::WRITE_RESOLUTION = new Keyword("write_resolution");
const Keyword* const Keyword::Z_MM = new Keyword("z_mm");

bool Keyword::matches(const Token& token, const Keyword* keyword) {
  if (token.is(keyword)) {
    return true;
  }
  if (token.isString() && keyword != nullptr) {
    return javaEqualsIgnoreCase(token.string(), keyword->getName());
  }
  return false;
}

}  // namespace freerouting::io::specctra::parser
