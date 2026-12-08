// Port of app.freerouting.rules.ClearanceMatrix
#include "freerouting/rules/ClearanceMatrix.hpp"

#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <climits>
#include <sstream>

namespace freerouting::rules {

using logger::FRLogger;

bool ClearanceMatrix::Row::MatrixEntry::isLayerDependent() const {
  for (size_t i = 1; i < layer.size(); i++) {
    if (layer[i] != layer[0]) return true;
  }
  return false;
}

ClearanceMatrix::Row ClearanceMatrix::newRow(const std::string& name) const {
  Row r;
  r.name = name;
  size_t layerCount = static_cast<size_t>(layerStructure_->count());
  r.column.assign(static_cast<size_t>(classCount_), Row::MatrixEntry{std::vector<int>(layerCount)});
  r.maxValue.assign(layerCount, 0);
  return r;
}

ClearanceMatrix::ClearanceMatrix(int classCount,
                                 board::model::structure::LayerStructurePtr layerStructure,
                                 const std::vector<std::string>& names)
    : layerStructure_(std::move(layerStructure)), classCount_(std::max(classCount, 1)) {
  for (int i = 0; i < classCount_; i++) row_.push_back(newRow(names.at(static_cast<size_t>(i))));
  maxValueOnLayer_.assign(static_cast<size_t>(layerStructure_->count()), 0);
}

ClearanceMatrix ClearanceMatrix::getDefaultInstance(
    board::model::structure::LayerStructurePtr layerStructure, int defaultValue) {
  ClearanceMatrix result(2, std::move(layerStructure), {"null", "default"});
  result.setDefaultValue(defaultValue);
  return result;
}

int ClearanceMatrix::getNo(const std::string& name) const {
  for (int i = 0; i < classCount_; i++) {
    if (javaEqualsIgnoreCase(row_[static_cast<size_t>(i)].name, name)) return i;
  }
  return -1;
}

std::string ClearanceMatrix::getName(int clearanceClassIndex) const {
  if (clearanceClassIndex < 0 || clearanceClassIndex >= static_cast<int>(row_.size())) {
    FRLogger::warn("ClearanceMatrix.get_name: clearanceClassIndex out of range");
    return {};
  }
  return row_[static_cast<size_t>(clearanceClassIndex)].name;
}

void ClearanceMatrix::setDefaultValue(int value) {
  for (int i = 0; i < layerStructure_->count(); i++) setDefaultValue(i, value);
}

void ClearanceMatrix::setDefaultValue(int layer, int value) {
  for (int i = 1; i < classCount_; i++) {
    for (int j = 1; j < classCount_; j++) setValue(i, j, layer, value);
  }
}

void ClearanceMatrix::setValue(int classI, int classJ, int value) {
  for (int layer = 0; layer < layerStructure_->count(); layer++) {
    setValue(classI, classJ, layer, value);
  }
}

void ClearanceMatrix::setValue(int classI, int classJ, int layer, int value) {
  Row& currentRow = row_.at(static_cast<size_t>(classJ));
  Row::MatrixEntry& currentEntry = currentRow.column.at(static_cast<size_t>(classI));
  value = std::max(value, 0);
  if (value % 2 != 0) {
    if (value == INT_MAX) {
      value--;
    } else {
      value++;
    }
  }
  size_t l = static_cast<size_t>(layer);
  currentEntry.layer.at(l) = value;
  currentRow.maxValue[l] = std::max(currentRow.maxValue[l], value);
  maxValueOnLayer_[l] = std::max(maxValueOnLayer_[l], value);
}

void ClearanceMatrix::setInnerValue(int classI, int classJ, int value) {
  for (int layer = 1; layer < layerStructure_->count() - 1; layer++) {
    setValue(classI, classJ, layer, value);
  }
}

int ClearanceMatrix::getValue(int classI, int classJ, int layer, bool addSafetyMargin) const {
  int layerCount = layerStructure_->count();
  if (classI < 0 || classI >= classCount_ || classJ < 0 || classJ >= classCount_ || layer < 0 ||
      layer >= layerCount) {
    if (FRLogger::isGranularTraceActive()) {
      std::ostringstream msg;
      msg << "Clearance request out of bounds: class_i=" << classI << " (max=" << (classCount_ - 1)
          << "), class_j=" << classJ << " (max=" << (classCount_ - 1) << "), layer=" << layer
          << " (max=" << (layerCount - 1) << "), returning 0";
      FRLogger::trace("ClearanceMatrix.get_value", "out_of_bounds", msg.str(), "Clearance Check");
    }
    return 0;
  }
  int valueFromTheMatrix =
      row_[static_cast<size_t>(classJ)].column[static_cast<size_t>(classI)].layer[static_cast<size_t>(layer)];
  int finalValue =
      addSafetyMargin ? valueFromTheMatrix + clearance_safety_margin : valueFromTheMatrix;
  if (FRLogger::isGranularTraceActive()) {
    std::ostringstream msg;
    msg << "Clearance value: class_i=" << classI << " (" << row_[static_cast<size_t>(classI)].name
        << "), class_j=" << classJ << " (" << row_[static_cast<size_t>(classJ)].name
        << "), layer=" << layer << " (" << layerStructure_->layers[static_cast<size_t>(layer)].name
        << "), base_value=" << valueFromTheMatrix << " (" << (valueFromTheMatrix / 10000.0)
        << "mm), safety_margin=" << (addSafetyMargin ? clearance_safety_margin : 0)
        << ", finalValue=" << finalValue << " (" << (finalValue / 10000.0) << "mm)";
    FRLogger::trace("ClearanceMatrix.get_value", "clearance_retrieved", msg.str(),
                    "Clearance Check");
  }
  return finalValue;
}

int ClearanceMatrix::maxValue(int classI, int layer) const {
  int i = std::min(std::max(classI, 0), classCount_ - 1);
  int layerIndex = std::min(std::max(layer, 0), layerStructure_->count() - 1);
  return row_[static_cast<size_t>(i)].maxValue[static_cast<size_t>(layerIndex)];
}

int ClearanceMatrix::maxValue(int layer) const {
  int layerIndex = std::min(std::max(layer, 0), layerStructure_->count() - 1);
  return maxValueOnLayer_[static_cast<size_t>(layerIndex)];
}

bool ClearanceMatrix::isLayerDependent(int classI, int classJ) const {
  return row_.at(static_cast<size_t>(classJ)).column.at(static_cast<size_t>(classI)).isLayerDependent();
}

bool ClearanceMatrix::isInnerLayerDependent(int classI, int classJ) const {
  int layerCount = layerStructure_->count();
  if (layerCount <= 2) return false;
  const auto& entry = row_.at(static_cast<size_t>(classJ)).column.at(static_cast<size_t>(classI));
  int compareValue = entry.layer[1];
  for (int l = 2; l < layerCount - 1; l++) {
    if (entry.layer[static_cast<size_t>(l)] != compareValue) return true;
  }
  return false;
}

const ClearanceMatrix::Row* ClearanceMatrix::getRow(int index) const {
  if (index < 0 || index >= static_cast<int>(row_.size())) {
    FRLogger::warn("ClearanceMatrix.get_row: no out of range");
    return nullptr;
  }
  return &row_[static_cast<size_t>(index)];
}

bool ClearanceMatrix::appendClass(const std::string& className) {
  if (getNo(className) >= 0) return false;
  int oldClassCount = classCount_;
  ++classCount_;
  size_t layerCount = static_cast<size_t>(layerStructure_->count());
  for (Row& r : row_) r.column.push_back(Row::MatrixEntry{std::vector<int>(layerCount)});
  row_.push_back(newRow(className));
  for (int i = 0; i < oldClassCount; i++) {
    for (int j = 0; j < static_cast<int>(layerCount); j++) {
      int defaultValue = getValue(1, i, j, false);
      setValue(oldClassCount, i, j, defaultValue);
      setValue(i, oldClassCount, j, defaultValue);
    }
  }
  for (int j = 0; j < static_cast<int>(layerCount); j++) {
    int defaultValue = getValue(1, 1, j, false);
    setValue(oldClassCount, oldClassCount, j, defaultValue);
  }
  return true;
}

void ClearanceMatrix::removeClass(int index) {
  --classCount_;
  row_.erase(row_.begin() + index);
  for (Row& r : row_) r.column.erase(r.column.begin() + index);
  recomputeMaxValues();
}

void ClearanceMatrix::recomputeMaxValues() {
  std::fill(maxValueOnLayer_.begin(), maxValueOnLayer_.end(), 0);
  for (Row& currentRow : row_) {
    for (size_t layer = 0; layer < maxValueOnLayer_.size(); layer++) {
      int max = 0;
      for (const auto& entry : currentRow.column) max = std::max(max, entry.layer[layer]);
      currentRow.maxValue[layer] = max;
      maxValueOnLayer_[layer] = std::max(maxValueOnLayer_[layer], max);
    }
  }
}

bool ClearanceMatrix::isEqual(int first, int second) const {
  if (first == second) return true;
  if (first < 0 || second < 0 || first >= classCount_ || second >= classCount_) return false;
  const Row& row1 = row_[static_cast<size_t>(first)];
  const Row& row2 = row_[static_cast<size_t>(second)];
  for (int i = 1; i < classCount_; i++) {
    if (!(row1.column[static_cast<size_t>(i)] == row2.column[static_cast<size_t>(i)])) return false;
  }
  return true;
}

}  // namespace freerouting::rules
