#pragma once
// Port of app.freerouting.core.library.BoardLibrary

#include "freerouting/core/library/LogicalPart.hpp"
#include "freerouting/core/library/Packages.hpp"
#include "freerouting/core/library/Padstacks.hpp"

#include <memory>
#include <string>
#include <vector>

namespace freerouting::core::library {

/// Describes a board library of packages and padstacks. Owns the padstack and package lists.
///
/// isUsed(padstack, board) is implemented in board/facade (it needs the board item list).
class BoardLibrary {
 public:
  BoardLibrary() = default;
  BoardLibrary(std::unique_ptr<Padstacks> padstacks, std::unique_ptr<Packages> packages)
      : padstacks(std::move(padstacks)), packages(std::move(packages)) {}

  std::unique_ptr<Padstacks> padstacks;
  std::unique_ptr<Packages> packages;
  LogicalParts logicalParts;

  int viaPadstackCount() const { return static_cast<int>(viaPadstacks_.size()); }
  /// Via padstack number no; nullptr if out of range.
  Padstack* getViaPadstack(int no) const;
  /// Via padstack with name; nullptr if none.
  Padstack* getViaPadstack(const std::string& name) const;
  std::vector<Padstack*> getViaPadstacks() const { return viaPadstacks_; }
  void setViaPadstacks(std::vector<Padstack*> padstacks) { viaPadstacks_ = std::move(padstacks); }
  /// Appends padstack to the via padstacks; false if one with the same name exists.
  bool addViaPadstack(Padstack* padstack);
  /// Removes padstack from the via padstacks; false if not found.
  bool removeViaPadstack(Padstack* padstack);
  /// The via padstack mirrored at the layer stack centre; nullptr if none.
  Padstack* getMirroredViaPadstack(Padstack* viaPadstack) const;

 private:
  std::vector<Padstack*> viaPadstacks_;
};

}  // namespace freerouting::core::library
