#include "foxglove_bridge/bridge.hpp"
#include <exception>
#include <iostream>
#include <string_view>

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string_view(argv[1]) == "--build-id") {
    std::cout << "aether-readonly-1/3.6.3/0.30.2" << std::endl;
    return 0;
  }
  if (argc != 1) return 2;  // No remaps or parameter overrides.
  try {
    return foxglove_bridge::run();
  } catch (const std::exception & error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
