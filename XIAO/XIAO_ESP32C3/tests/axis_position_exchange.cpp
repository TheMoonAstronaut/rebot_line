// stdin/stdout fake USB exchange using the actual .ino and timer ISR mock.
#include "AxisTestHarness.h"
#include <iostream>
int main() {
  fresh();arm();manualReference=true;zeroSequence=7;
  std::string request;std::getline(std::cin,request);Serial.rx+=request+"\n";run(120000);
  const auto output=timer.status();
  printf("{\"pos\":%lld,\"total\":%u,\"move_id\":%u,\"move_state\":%u,\"fault\":%u,\"enabled\":%u,\"zero\":%u}\n",
         (long long)output.position,output.total,positionMove.id(),unsigned(positionMove.state()),unsigned(fault),unsigned(enabled),zeroSequence);
}
