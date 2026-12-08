case 8: { return Token::keyword(Keyword::OPEN_BRACKET); }
case 9: { return Token::keyword(Keyword::CLOSED_BRACKET); }
case 13: { yybegin(YYINITIAL); return Token::keyword(Keyword::OPEN_BRACKET); }
case 14: { yybegin(YYINITIAL); return Token::keyword(Keyword::CLOSED_BRACKET); }
case 16: { return Token::keyword(Keyword::ON); }
case 17: { return Token::keyword(Keyword::OFF); }
case 18: { yybegin(NAME); return Token::keyword(Keyword::VIA); }
case 19: { yybegin(NAME); return Token::keyword(Keyword::NET); }
case 20: { return Token::keyword(Keyword::PCB_SCOPE); }
case 21: { return Token::keyword(Keyword::PIN); }
case 22: { return Token::keyword(Keyword::FIX); }
case 23: { yybegin(YYINITIAL); return Token::keyword(Keyword::PCB_SCOPE); }
case 24: { return Token::keyword(Keyword::BACK); }
case 25: { return Token::keyword(Keyword::SIDE); }
case 26: { return Token::keyword(Keyword::TYPE); }
case 27: { yybegin(NAME); return Token::keyword(Keyword::COMPONENT_SCOPE); }
case 28: { yybegin(LAYER_NAME); return Token::keyword(Keyword::CIRCLE); }
case 29: { return Token::keyword(Keyword::VIAS); }
case 30: { return Token::keyword(Keyword::NONE); }
case 31: { yybegin(LAYER_NAME); return Token::keyword(Keyword::POLYGON_PATH); }
case 32: { yybegin(LAYER_NAME); return Token::keyword(Keyword::POLYGON); }
case 33: { return Token::keyword(Keyword::PINS); }
case 34: { yybegin(LAYER_NAME); return Token::keyword(Keyword::RECTANGLE); }
case 35: { return Token::keyword(Keyword::RULE); }
case 36: { yybegin(NAME); return Token::keyword(Keyword::WIRE); }
case 37: { return Token::keyword(Keyword::SPARE); }
case 38: { return Token::keyword(Keyword::SHAPE); }
case 39: { return Token::keyword(Keyword::ORDER); }
case 40: { yybegin(NAME); return Token::keyword(Keyword::LAYER); }
case 41: { return Token::keyword(Keyword::CLEARANCE); }
case 42: { yybegin(NAME); return Token::keyword(Keyword::CLASS); }
case 43: { yybegin(NAME); return Token::keyword(Keyword::IMAGE); }
case 44: { return Token::keyword(Keyword::POWER); }
case 45: { yybegin(NAME); return Token::keyword(Keyword::PLACE); }
case 46: { yybegin(NAME); return Token::keyword(Keyword::PLANE_SCOPE); }
case 47: { return Token::keyword(Keyword::RULES); }
case 48: { return Token::keyword(Keyword::FRONT); }
case 49: { return Token::keyword(Keyword::WIDTH); }
case 50: { return Token::keyword(Keyword::ATTACH); }
case 51: { return Token::keyword(Keyword::ACTIVE); }
case 52: { return Token::keyword(Keyword::SIGNAL); }
case 53: { return Token::keyword(Keyword::LENGTH); }
case 54: { return Token::keyword(Keyword::NORMAL); }
case 55: { return Token::keyword(Keyword::PARSER_SCOPE); }
case 56: { return Token::keyword(Keyword::ROUTES); }
case 57: { return Token::keyword(Keyword::ROTATE); }
case 58: { return Token::keyword(Keyword::FANOUT); }
case 59: { return Token::keyword(Keyword::FROMTO); }
case 60: { return Token::keyword(Keyword::WINDOW); }
case 61: { return Token::keyword(Keyword::WIRING_SCOPE); }
case 62: { yybegin(YYINITIAL); return Token::keyword(Keyword::SIGNAL); }
case 63: { return Token::keyword(Keyword::SESSION); }
case 64: { return Token::keyword(Keyword::OUTLINE); }
case 65: { return Token::keyword(Keyword::LIBRARY_SCOPE); }
case 66: { yybegin(NAME); return Token::keyword(Keyword::USE_VIA); }
case 67: { yybegin(NAME); return Token::keyword(Keyword::USE_NET); }
case 68: { return Token::keyword(Keyword::CONTROL); }
case 69: { return Token::keyword(Keyword::CLASSES); }
case 70: { return Token::keyword(Keyword::CIRCUIT); }
case 71: { return Token::keyword(Keyword::NETWORK_SCOPE); }
case 72: { yybegin(NAME); return Token::keyword(Keyword::KEEPOUT); }
case 73: { return Token::keyword(Keyword::ABSOLUTE); }
case 74: { return Token::keyword(Keyword::BOUNDARY); }
case 75: { return Token::keyword(Keyword::CONSTANT); }
case 76: { return Token::keyword(Keyword::VERTICAL); }
case 77: { return Token::keyword(Keyword::VIA_RULE); }
case 78: { yybegin(NAME); return Token::keyword(Keyword::PADSTACK); }
case 79: { return Token::keyword(Keyword::POSITION); }
case 80: { yybegin(NAME); return Token::keyword(Keyword::HOST_CAD); }
case 81: { return Token::keyword(Keyword::AUTOROUTE); }
case 82: { return Token::keyword(Keyword::STRUCTURE_SCOPE); }
case 83: { return Token::keyword(Keyword::LOCK_TYPE); }
case 84: { yybegin(NAME); return Token::keyword(Keyword::USE_LAYER); }
case 85: { return Token::keyword(Keyword::VIA_COSTS); }
case 86: { return Token::keyword(Keyword::POSTROUTE); }
case 87: { return Token::keyword(Keyword::PLACEMENT_SCOPE); }
case 88: { return Token::keyword(Keyword::SNAP_ANGLE); }
case 89: { yybegin(NAME); return Token::keyword(Keyword::LAYER_RULE); }
case 90: { return Token::keyword(Keyword::VIA_AT_SMD); }
case 91: { return Token::keyword(Keyword::PULL_TIGHT); }
case 92: { return Token::keyword(Keyword::RESOLUTION_SCOPE); }
case 93: { return Token::keyword(Keyword::FLIP_STYLE); }
case 94: { return Token::keyword(Keyword::HORIZONTAL); }
case 95: { return Token::keyword(Keyword::SHOVE_FIXED); }
case 96: { return Token::keyword(Keyword::CLASS_CLASS); }
case 97: { yybegin(NAME); return Token::keyword(Keyword::VIA_KEEPOUT); }
case 98: { return Token::keyword(Keyword::NETWORK_OUT); }
case 99: { yybegin(IGNORE_QUOTE); return Token::keyword(Keyword::STRING_QUOTE); }
case 100: { yybegin(NAME); return Token::keyword(Keyword::LOGICAL_PART); }
case 101: { return Token::keyword(Keyword::PART_LIBRARY_SCOPE); }
case 102: { return Token::keyword(Keyword::ROTATE_FIRST); }
case 103: { yybegin(NAME); return Token::keyword(Keyword::HOST_VERSION); }
case 104: { yybegin(NAME); return Token::keyword(Keyword::WIRE_KEEPOUT); }
case 105: { return Token::keyword(Keyword::START_PASS_NO); }
case 106: { return Token::keyword(Keyword::NINETY_DEGREE); }
case 107: { yybegin(LAYER_NAME); return Token::keyword(Keyword::POLYLINE_PATH); }
case 108: { return Token::keyword(Keyword::PLACE_CONTROL); }
case 109: { yybegin(NAME); return Token::keyword(Keyword::PLACE_KEEPOUT); }
case 110: { yybegin(NAME); return Token::keyword(Keyword::CLEARANCE_CLASS); }
case 111: { return Token::keyword(Keyword::PLANE_VIA_COSTS); }
case 112: { return Token::keyword(Keyword::FORTYFIVE_DEGREE); }
case 113: { return Token::keyword(Keyword::WRITE_RESOLUTION); }
case 114: { return Token::keyword(Keyword::START_RIPUP_COSTS); }
case 115: { return Token::keyword(Keyword::AUTOROUTE_SETTINGS); }
case 116: { return Token::keyword(Keyword::PREFERRED_DIRECTION); }
case 117: { yybegin(NAME); return Token::keyword(Keyword::LOGICAL_PART_MAPPING); }
case 118: { return Token::keyword(Keyword::GENERATED_BY_FREEROUTING); }
case 119: { return Token::keyword(Keyword::PREFERRED_DIRECTION_TRACE_COSTS); }
case 120: { return Token::keyword(Keyword::AGAINST_PREFERRED_DIRECTION_TRACE_COSTS); }
