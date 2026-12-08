#pragma once
// Port of app.freerouting.board.model.structure.AngleRestriction

namespace freerouting::board::model::structure {

enum class AngleRestriction { NONE, FORTYFIVE_DEGREE, NINETY_DEGREE };

inline AngleRestriction angleRestrictionValueOf(int i) { return static_cast<AngleRestriction>(i); }
inline int getValue(AngleRestriction r) { return static_cast<int>(r); }

}  // namespace freerouting::board::model::structure
