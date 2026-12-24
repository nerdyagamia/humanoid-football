#pragma once
int main() {
  input.assign(std::istreambuf_iterator<char>(std::cin), {});
  setup();
  for (int i = 0; i < 2500; i++) { loop(); clock_ms++; }
}
