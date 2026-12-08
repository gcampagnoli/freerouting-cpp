#include "freerouting/io/specctra/SesWriter.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Package.hpp"
#include "freerouting/core/library/Packages.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/io/specctra/SesNumbers.hpp"
#include "freerouting/io/specctra/SesTracePath.hpp"
#include "freerouting/io/specctra/parser/BoardShapeToDsn.hpp"
#include "freerouting/io/specctra/parser/Layer.hpp"
#include "freerouting/io/specctra/parser/Parser.hpp"
#include "freerouting/io/specctra/parser/Resolution.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <set>

namespace freerouting::io::specctra {

using logger = freerouting::logger::FRLogger;
using board::facade::BasicBoard;
using board::model::items::Item;
using board::model::structure::FixedState;
using datastructures::IdentifierType;
using datastructures::IndentFileWriter;
namespace planar = geometry::planar;
namespace library = core::library;

namespace {

std::string replaceAll(std::string text, const std::string& from, const std::string& to) {
  if (from.empty()) return text;
  std::size_t pos = 0;
  while ((pos = text.find(from, pos)) != std::string::npos) {
    text.replace(pos, from.size(), to);
    pos += to.size();
  }
  return text;
}

parser::LayerPtr dsnLayer(const BasicBoard& board, int layerIndex) {
  const board::model::structure::Layer& boardLayer = board.layerStructure->layers[layerIndex];
  return std::make_shared<parser::Layer>(boardLayer.name, layerIndex, boardLayer.isSignal);
}

Rational boardSessionScale(const BasicBoard& board) {
  return SesNumbers::sessionScale(board, board.communication->unit, board.communication->resolution);
}

void writeComponent(BasicBoard& board, const IdentifierType& identifierType, IndentFileWriter& file,
                    const board::model::structure::Component& component) {
  file.newLine();
  file.write("(place ");
  identifierType.write(component.name, file.stream());
  std::optional<planar::FloatPoint> origin = component.getExactLocation();
  if (!origin) throwJavaNullPointer("SesWriter.writeComponent: component location");
  const Rational scale = boardSessionScale(board);
  file.write(" " + SesNumbers::format(SesNumbers::fromDouble(origin->x) / scale));
  file.write(" " + SesNumbers::format(SesNumbers::fromDouble(origin->y) / scale));
  if (component.placedOnFront()) {
    file.write(" front ");
  } else {
    file.write(" back ");
  }
  file.write(SesWriter::formatPlacementRotation(component.getRotationInDegree()));
  if (component.positionFixed && !board.communication->hostCadIsKiCad()) {
    file.newLine();
    file.write(" (lock_type position)");
  }
  file.write(")");
}

void writeComponents(BasicBoard& board, const IdentifierType& identifierType, IndentFileWriter& file,
                     const library::Package* pkg) {
  std::vector<Item*> boardItems = board.getItems();
  bool componentFound = false;
  for (int i = 1; i <= board.components.count(); i++) {
    const board::model::structure::Component* currentComponent = board.components.get(i);
    if (currentComponent->getPackage() == pkg) {
      bool undeletedItemFound = false;
      for (Item* currentItem : boardItems) {
        if (currentItem->getComponentId() == currentComponent->id) {
          undeletedItemFound = true;
          break;
        }
      }
      if (undeletedItemFound) {
        if (!componentFound) {
          file.startScope();
          file.write("component ");
          identifierType.write(pkg->name, file.stream());
          componentFound = true;
        }
        writeComponent(board, identifierType, file, *currentComponent);
      }
    }
  }
  if (componentFound) {
    file.endScope();
  }
}

void writePlacement(BasicBoard& board, const IdentifierType& identifierType, IndentFileWriter& file) {
  file.startScope();
  file.write("placement");
  parser::Resolution::writeScope(file, *board.communication);
  if (board.library->packages != nullptr) {
    for (int i = 1; i <= board.library->packages->count(); i++) {
      writeComponents(board, identifierType, file, board.library->packages->get(i));
    }
  }
  file.endScope();
}

void writePinName(BasicBoard& board, const IdentifierType& identifierType, IndentFileWriter& file,
                  const board::model::items::Pin& pin) {
  const board::model::structure::Component* component = board.components.get(pin.getComponentId());
  if (component != nullptr) {
    identifierType.write(component->name, file.stream());
    file.write("-");
    const library::Package::Pin* packagePin = component->getPackage()->getPin(pin.getPinIndex());
    identifierType.write(packagePin->name, file.stream());
  } else {
    logger::warn("SesWriter.writeWasIs: component not found");
  }
}

void writeWasIs(BasicBoard& board, const IdentifierType& identifierType, IndentFileWriter& file) {
  file.startScope();
  file.write("was_is");
  for (board::model::items::Pin* currentPin : board.getPins()) {
    board::model::items::Pin* swappedWith = currentPin->getChangedTo();
    if (swappedWith != currentPin) {
      file.newLine();
      file.write("(pins ");
      writePinName(board, identifierType, file, *currentPin);
      file.write(" ");
      writePinName(board, identifierType, file, *swappedWith);
      file.write(")");
    }
  }
  file.endScope();
}

void writePadstack(const library::Padstack& padstack, const BasicBoard& board,
                   const IdentifierType& identifierType, const CoordinateTransform& coordinateTransform,
                   IndentFileWriter& file) {
  int firstLayerNo = 0;
  while (firstLayerNo < board.getLayerCount() && padstack.getShape(firstLayerNo) == nullptr) {
    ++firstLayerNo;
  }
  int lastLayerNo = board.getLayerCount() - 1;
  while (lastLayerNo >= 0 && padstack.getShape(lastLayerNo) == nullptr) {
    --lastLayerNo;
  }
  if (firstLayerNo >= board.getLayerCount() || lastLayerNo < 0) {
    logger::warn("SesWriter.writePadstack: padstack shape not found");
    return;
  }
  file.startScope();
  file.write("padstack ");
  identifierType.write(padstack.name, file.stream());
  for (int i = firstLayerNo; i <= lastLayerNo; i++) {
    planar::ConvexShapePtr currentBoardShape = padstack.getShape(i);
    if (currentBoardShape == nullptr) {
      continue;
    }
    parser::ShapePtr currentShape = parser::boardToDsnRel(coordinateTransform, *currentBoardShape, dsnLayer(board, i));
    if (currentShape == nullptr) throwJavaNullPointer("SesWriter.writePadstack: shape");
    file.startScope();
    file.write("shape");
    currentShape->writeScopeInt(file, identifierType);
    file.endScope();
  }
  if (!padstack.attachAllowed) {
    file.newLine();
    file.write("(attach off)");
  }
  file.endScope();
}

void writeLibrary(BasicBoard& board, const IdentifierType& identifierType,
                  const CoordinateTransform& coordinateTransform, IndentFileWriter& file) {
  file.startScope();
  file.write("library_out ");
  std::set<std::string> writtenPadstackNames;
  for (int i = 0; i < board.library->viaPadstackCount(); i++) {
    library::Padstack* viaPadstack = board.library->getViaPadstack(i);
    if (viaPadstack == nullptr || !writtenPadstackNames.insert(viaPadstack->name).second) {
      continue;
    }
    writePadstack(*viaPadstack, board, identifierType, coordinateTransform, file);
  }
  file.endScope();
}

void writeFixedState(IndentFileWriter& file, FixedState fixedState) {
  if (static_cast<int>(fixedState) <= static_cast<int>(FixedState::SHOVE_FIXED)) {
    return;
  }
  file.newLine();
  file.write("(type ");
  if (board::model::structure::isFix(fixedState)) {
    file.write("fix)");
  } else {
    file.write("protect)");
  }
}

void writeWire(board::model::trace::PolylineTrace& wire, BasicBoard& board, const IdentifierType& identifierType,
               const CoordinateTransform& coordinateTransform, IndentFileWriter& file) {
  const std::string& layer = board.layerStructure->layers[wire.getLayer()].name;
  const Rational scale = boardSessionScale(board);
  Rational width = Rational(2LL * wire.getHalfWidth()) / scale;
  SesTracePath path = SesTracePath::from(wire, coordinateTransform, scale);
  file.startScope();
  file.write("wire");
  path.write(layer, width, identifierType, file);
  writeFixedState(file, wire.getFixedState());
  file.endScope();
}

void writeVia(board::model::items::Via& via, BasicBoard& board, const IdentifierType& identifierType,
              IndentFileWriter& file) {
  library::Padstack* viaPadstack = via.getPadstack();
  datastructures::BigIntAux::RationalCoordinates center = via.getCenter()->exactCoordinates();
  const Rational scale = boardSessionScale(board);
  file.startScope();
  file.write("via ");
  identifierType.write(viaPadstack->name, file.stream());
  file.write(" ");
  file.write(SesNumbers::format(Rational(center.x) / Rational(center.z) / scale));
  file.write(" ");
  file.write(SesNumbers::format(Rational(center.y) / Rational(center.z) / scale));
  writeFixedState(file, via.getFixedState());
  file.endScope();
}

void writeConductionArea(board::model::items::ConductionArea& conductionArea, BasicBoard& board,
                         const IdentifierType& identifierType, const CoordinateTransform& coordinateTransform,
                         IndentFileWriter& file) {
  if (conductionArea.netCount() != 1) {
    logger::warn("SesWriter.writeConductionArea: unexpected net count");
    return;
  }
  planar::AreaPtr currentArea = conductionArea.getArea();
  parser::LayerPtr conductionLayer = dsnLayer(board, conductionArea.getLayer());
  planar::ShapePtr boundaryShape;
  std::vector<planar::ShapePtr> holes;
  if (auto shape = std::dynamic_pointer_cast<const planar::Shape>(currentArea)) {
    boundaryShape = shape;
  } else {
    boundaryShape = currentArea->getBorder();
    holes = currentArea->getHoles();
  }
  file.startScope();
  file.write("wire ");
  parser::ShapePtr dsnShape = parser::boardToDsn(coordinateTransform, *boundaryShape, conductionLayer);
  if (dsnShape != nullptr) {
    dsnShape->writeScopeInt(file, identifierType);
  }
  for (const planar::ShapePtr& hole : holes) {
    parser::ShapePtr dsnHole = parser::boardToDsn(coordinateTransform, *hole, conductionLayer);
    if (dsnHole == nullptr) throwJavaNullPointer("SesWriter.writeConductionArea: hole");
    dsnHole->writeHoleScope(file, identifierType);
  }
  file.endScope();
}

void writeNet(int netNumber, BasicBoard& board, const IdentifierType& identifierType,
              const CoordinateTransform& coordinateTransform, IndentFileWriter& file) {
  std::vector<Item*> netItems = board.getConnectableItems(netNumber);
  bool headerWritten = false;
  for (Item* currentItem : netItems) {
    if (board::model::structure::isFix(currentItem->getFixedState())) {
      continue;
    }
    auto* wire = dynamic_cast<board::model::trace::PolylineTrace*>(currentItem);
    auto* via = dynamic_cast<board::model::items::Via*>(currentItem);
    auto* area = dynamic_cast<board::model::items::ConductionArea*>(currentItem);
    bool isConductionArea = area != nullptr && board.layerStructure->layers[currentItem->firstLayer()].isSignal;
    if (!headerWritten && (wire != nullptr || via != nullptr || isConductionArea)) {
      file.startScope();
      file.write("net ");
      rules::Net* currentNet = board.rules->nets.get(netNumber);
      if (currentNet == nullptr) {
        logger::warn("SesWriter.writeNet: net not found");
      } else {
        identifierType.write(currentNet->name, file.stream());
      }
      headerWritten = true;
    }
    if (wire != nullptr) {
      writeWire(*wire, board, identifierType, coordinateTransform, file);
    } else if (via != nullptr) {
      writeVia(*via, board, identifierType, file);
    } else if (isConductionArea) {
      writeConductionArea(*area, board, identifierType, coordinateTransform, file);
    }
  }
  if (headerWritten) {
    file.endScope();
  }
}

void writeNetwork(BasicBoard& board, const IdentifierType& identifierType,
                  const CoordinateTransform& coordinateTransform, IndentFileWriter& file) {
  file.startScope();
  file.write("network_out ");
  for (int i = 1; i <= board.rules->nets.maxNetNumber(); i++) {
    writeNet(i, board, identifierType, coordinateTransform, file);
  }
  file.endScope();
}

void writeRoutes(BasicBoard& board, const IdentifierType& identifierType,
                 const CoordinateTransform& coordinateTransform, IndentFileWriter& file) {
  file.startScope();
  file.write("routes ");
  parser::Resolution::writeScope(file, *board.communication);
  parser::Parser::writeScope(file, board.communication->specctraParserInfo, identifierType, true);
  writeLibrary(board, identifierType, coordinateTransform, file);
  writeNetwork(board, identifierType, coordinateTransform, file);
  file.endScope();
}

void writeSessionScope(BasicBoard& board, const IdentifierType& identifierType, IndentFileWriter& file,
                       const std::string& sessionName, const std::string& designName) {
  if (!board.communication->coordinateTransform) {
    throwJavaNullPointer("SesWriter.writeSessionScope: coordinate transform");
  }
  double scaleFactor = board.communication->coordinateTransform->dsnToBoard(1) / board.communication->resolution;
  const CoordinateTransform coordinateTransform(scaleFactor, 0, 0);
  file.startScope(false);
  file.write("session ");
  identifierType.write(sessionName, file.stream());
  file.newLine();
  file.write("(base_design ");
  identifierType.write(designName, file.stream());
  file.write(")");
  writePlacement(board, identifierType, file);
  writeWasIs(board, identifierType, file);
  writeRoutes(board, identifierType, coordinateTransform, file);
  file.endScope();
}

}  // namespace

void SesWriter::write(BasicBoard& board, std::ostream& out, const std::string& designName) {
  IndentFileWriter outputFile(out);
  std::string sessionName = replaceAll(designName, ".dsn", ".ses");
  std::vector<std::string> reservedChars = {"(", ")", " ", ";", "-", "_", "/", "~", "{", "}"};
  IdentifierType identifierType(reservedChars, board.communication->specctraParserInfo.stringQuote);
  writeSessionScope(board, identifierType, outputFile, sessionName, designName);
  outputFile.flush();
}

std::string SesWriter::formatPlacementRotation(double degrees) {
  return Decimal::valueOf(degrees).stripTrailingZeros().toPlainString();
}

}  // namespace freerouting::io::specctra
