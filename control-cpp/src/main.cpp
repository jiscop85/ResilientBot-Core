#include <iostream>
#include <string>

#include "rb/engine.hpp"

int main() {
  std::ios::sync_with_stdio(false);
  rb::Session session;
  std::string line;
  while (std::getline(std::cin, line)) {
    const auto reply = session.answer(line);
    if (!reply) break;
    std::cout << *reply << '\n' << std::flush;
  }
}
