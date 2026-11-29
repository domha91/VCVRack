#pragma once
// Tuning files.  Both loaders produce the scale as cents above the root: element 0 is 0 and the last element is the
// period (usually 1200).  `name` receives the description inside the file when there is one.
#include <string>
#include <vector>

namespace DominicStudio {

bool loadScala(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error);
bool loadTun(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error);

}  // namespace DominicStudio
