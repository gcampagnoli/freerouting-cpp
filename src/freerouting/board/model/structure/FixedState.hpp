#pragma once
// Port of app.freerouting.board.model.structure.FixedState

namespace freerouting::board::model::structure {

/// Sorted fixed states of board items (ordinal order matters: compared with < and >).
enum class FixedState { UNFIXED, SHOVE_FIXED, USER_FIXED, SYSTEM_FIXED, INPUT_FIXED };

inline bool isFix(FixedState s) {
  return s == FixedState::SYSTEM_FIXED || s == FixedState::INPUT_FIXED;
}
inline bool isPreservedRoute(FixedState s) {
  return s == FixedState::USER_FIXED || s == FixedState::INPUT_FIXED;
}
inline const char* toString(FixedState s) {
  switch (s) {
    case FixedState::UNFIXED: return "UNFIXED";
    case FixedState::SHOVE_FIXED: return "SHOVE_FIXED";
    case FixedState::USER_FIXED: return "USER_FIXED";
    case FixedState::SYSTEM_FIXED: return "SYSTEM_FIXED";
    case FixedState::INPUT_FIXED: return "INPUT_FIXED";
  }
  return "";
}

}  // namespace freerouting::board::model::structure
