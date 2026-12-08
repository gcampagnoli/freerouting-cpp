#pragma once
// Port of app.freerouting.rules.ClearanceMatrix

#include "freerouting/board/model/structure/LayerStructure.hpp"

#include <string>
#include <vector>

namespace freerouting::rules {

/// NxN matrix of the required clearances between clearance classes, per layer.
class ClearanceMatrix {
 public:
  /// Safety margin added to clearances to avoid rounding problems.
  static constexpr int clearance_safety_margin = 16;

  /// Row of the matrix: the clearances from class `name` to all classes.
  struct Row {
    std::string name;
    /// column[i].layer[l] = clearance to class i on layer l.
    struct MatrixEntry {
      std::vector<int> layer;
      bool operator==(const MatrixEntry&) const = default;
      bool isLayerDependent() const;
    };
    std::vector<MatrixEntry> column;
    std::vector<int> maxValue;
  };

  /// Creates a matrix with classCount classes (at least 1) named names; all values 0.
  ClearanceMatrix(int classCount, board::model::structure::LayerStructurePtr layerStructure,
                  const std::vector<std::string>& names);

  /// Matrix with the classes "null" and "default", the default value set between them.
  static ClearanceMatrix getDefaultInstance(
      board::model::structure::LayerStructurePtr layerStructure, int defaultValue);

  /// Index of the class with name (ignoring case); -1 if not found.
  int getNo(const std::string& name) const;
  /// Name of the class; empty string (Java null) if out of range.
  std::string getName(int clearanceClassIndex) const;

  /// Sets the value of all clearance classes except class 0 to value on all layers.
  void setDefaultValue(int value);
  void setDefaultValue(int layer, int value);
  /// Sets the clearance between classI and classJ on all layers.
  void setValue(int classI, int classJ, int value);
  /// Sets the clearance between classI and classJ on layer (rounded up to an even value).
  void setValue(int classI, int classJ, int layer, int value);
  /// Sets the clearance between classI and classJ on the inner layers.
  void setInnerValue(int classI, int classJ, int value);

  /// Required clearance between classI and classJ on layer; 0 if out of range.
  int getValue(int classI, int classJ, int layer, bool addSafetyMargin) const;
  /// Maximum clearance from classI to any class on layer.
  int maxValue(int classI, int layer) const;
  /// Maximum clearance on layer.
  int maxValue(int layer) const;

  bool isLayerDependent(int classI, int classJ) const;
  bool isInnerLayerDependent(int classI, int classJ) const;

  /// Row index; nullptr if out of range.
  const Row* getRow(int index) const;
  int getClassCount() const { return classCount_; }
  int getLayerCount() const { return layerStructure_->count(); }

  /// Half of the clearance of the class to itself (rounded up).
  int clearanceCompensationValue(int clearanceClassIndex, int layer) const {
    return (getValue(clearanceClassIndex, clearanceClassIndex, layer, false) + 1) / 2;
  }

  /// Appends a class with the values of the default class; false if the name exists.
  bool appendClass(const std::string& className);
  /// Removes the class with the given index.
  void removeClass(int index);

  /// True if the classes first and second have the same clearances to all classes.
  bool isEqual(int first, int second) const;

 private:
  Row newRow(const std::string& name) const;
  void recomputeMaxValues();

  board::model::structure::LayerStructurePtr layerStructure_;
  std::vector<int> maxValueOnLayer_;
  int classCount_;
  std::vector<Row> row_;
};

}  // namespace freerouting::rules
