#include "tuning.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

// Reading Scala (.scl) and TUN (.tun) tuning files into a list of cents.  Standard library only.

namespace DominicStudio {

bool loadScala(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error) {
    std::ifstream f(path.c_str());
    if (!f) {
        if (error) *error = "Could not open Scala file";
        return false;
    }

    std::vector<std::string> lines;
    std::string line;
    while (std::getline(f, line)) {
        size_t comment = line.find('!');
        if (comment != std::string::npos)
            line.erase(comment);
        if (line.find_first_not_of(" \t\r\n") != std::string::npos)
            lines.push_back(line);
    }
    if (lines.size() < 2) {
        if (error) *error = "Incomplete Scala file";
        return false;
    }

    if (name)
        *name = lines[0];
    int count = 0;
    std::istringstream(lines[1]) >> count;
    if (count <= 0) {
        if (error) *error = "Invalid Scala degree count";
        return false;
    }

    cents->clear();
    cents->push_back(0.0);
    for (int i = 0; i < count; ++i) {
        if (size_t(i + 2) >= lines.size()) {
            if (error) *error = "Missing Scala intervals";
            cents->clear();
            return false;
        }
        std::string token;
        std::istringstream(lines[i + 2]) >> token;
        try {
            size_t slash = token.find('/');
            if (slash != std::string::npos) {
                double a = std::stod(token.substr(0, slash));
                double b = std::stod(token.substr(slash + 1));
                if (a <= 0.0 || b <= 0.0)
                    throw std::runtime_error("invalid ratio");
                cents->push_back(1200.0 * std::log2(a / b));
            }
            else {
                cents->push_back(std::stod(token));
            }
        }
        catch (...) {
            if (error) *error = "Invalid Scala interval: " + token;
            cents->clear();
            return false;
        }
    }

    // Scala files normally end with the period, so this vector is degree 0..period.
    if (cents->size() < 2 || cents->back() <= 0.0) {
        if (error) *error = "Scala scale has no positive period";
        cents->clear();
        return false;
    }
    return true;
}

bool loadTun(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error) {
    std::ifstream f(path.c_str());
    if (!f) {
        if (error) *error = "Could not open TUN file";
        return false;
    }

    cents->clear();
    std::string line;
    while (std::getline(f, line)) {
        size_t comment = line.find_first_of("#;");
        if (comment != std::string::npos)
            line.erase(comment);

        size_t equals = line.find('=');
        if (equals != std::string::npos) {
            std::string key = line.substr(0, equals);
            if (name && key.find("name") != std::string::npos)
                *name = line.substr(equals + 1);
            continue;
        }

        std::istringstream ss(line);
        double v;
        if (ss >> v)
            cents->push_back(v);
    }

    if (cents->empty()) {
        if (error) *error = "No numeric intervals found in TUN";
        return false;
    }
    if (std::fabs(cents->front()) > 1e-6)
        cents->insert(cents->begin(), 0.0);
    if (cents->size() < 2 || cents->back() <= 0.0) {
        if (error) *error = "TUN scale has no positive period";
        cents->clear();
        return false;
    }
    return true;
}


}  // namespace DominicStudio
