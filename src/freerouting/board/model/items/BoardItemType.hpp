#pragma once
// Port of app.freerouting.board.model.items.BoardItemType

namespace freerouting::board::model::items {

enum class BoardItemType {
  TRACE,
  PIN,
  VIA,
  OBSTACLE_AREA,
  VIA_OBSTACLE_AREA,
  WIRE_OBSTACLE_AREA,
  CONDUCTION_AREA,
  COMPONENT_OBSTACLE_AREA,
  BOARD_OUTLINE,
  COMPONENT_OUTLINE,
  OTHER
};

}  // namespace freerouting::board::model::items
