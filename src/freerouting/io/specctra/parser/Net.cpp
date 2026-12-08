#include "freerouting/io/specctra/parser/Net.hpp"

#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/rules/Net.hpp"

namespace freerouting::io::specctra::parser {

void Net::writeNetId(const rules::Net& net, datastructures::IndentFileWriter& file,
                     const datastructures::IdentifierType& identifierType) {
  file.write("net ");
  identifierType.write(net.name, file.stream());
  file.write(" ");
  file.write(std::to_string(net.subnetNumber));
}

}  // namespace freerouting::io::specctra::parser
