#include <gtsam/inference/Symbol.h>
#include <iostream>

int main() {
  gtsam::Symbol sym(8214565720323784707ULL);
  std::cout << "Symbol: " << (char)sym.chr() << sym.index() << std::endl;
  return 0;
}
