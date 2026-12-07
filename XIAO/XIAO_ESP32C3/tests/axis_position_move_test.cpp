#include "AxisTestHarness.h"

void reference() { manualReference=true;originOffset=timer.status().position;zeroSequence=7; }
void move(uint32_t id,int64_t target,uint32_t budget=1000,uint32_t hz=500,uint32_t zero=7) {
  char s[180];snprintf(s,sizeof(s),"{\"cmd\":\"MOVE\",\"id\":%u,\"zero\":%u,\"target\":%lld,\"hz\":%u,\"budget\":%u}\n",id,zero,(long long)target,hz,budget);
  Serial.rx+=s;run(2);
}
int main() {
  fresh();arm();move(1,100);assert(!positionMove.active() && timer.status().total==0);
  reference();move(1,500);assert(positionMove.active());run(5000);
  assert(positionMove.state()==AxisPositionMove::State::Arrived && timer.status().position==500 && timer.status().total==500 && enabled);
  auto total=timer.status().total;run(1000);assert(timer.status().total==total);
  move(1,600);run(500);assert(timer.status().total==total); // Duplicate IDs cannot replay.
  move(2,-30,530);run(5000);assert(timer.status().position==-30 && timer.status().total==1030);
  puts("PASS exact forward/reverse positioning, hard pulse budget, hold at arrival, duplicate rejection");

  fresh();arm();reference();move(1,100,100,500,6);assert(!positionMove.active());
  move(1,100,99);assert(!positionMove.active());move(1,100,100,855);assert(!positionMove.active());
  assert(timer.status().total==0);
  puts("PASS wrong origin, short budget and speed cap reject without pulses");

  fresh();arm();reference();move(1,2000,2000);run(500);run(10,4);total=timer.status().total;run(1500,4);
  assert(positionMove.state()==AxisPositionMove::State::Aborted && !enabled && timer.status().total==total);
  run(50);move(2,2000,2000);assert(!positionMove.active());
  puts("PASS panel key cancels automatic move and requires deliberate re-arm");

  fresh();arm();reference();move(1,2000,2000);run(500);run(400,0,false);total=timer.status().total;
  run(500);assert(!enabled && !positionMove.active() && timer.status().total==total);
  puts("PASS lost heartbeat cannot continue or reconnect into motion");

  fresh();arm();reference();move(1,2000,2000);run(500);pins[LIMIT_POS_PIN]=0;total=timer.status().total;advance(4000);
  assert(timer.status().total==total);run(10);assert(!positionMove.active() && fault==AxisFault::PositiveEnd && !enabled);
  puts("PASS limit ISR stops positioning before the control loop");

  fresh();physical=-300;physicalInputs();stepHook=physicalStep;arm();manualReference=true;originOffset=300;zeroSequence=7;
  move(1,300,600);run(5000);
  assert(positionMove.state()==AxisPositionMove::State::Arrived && physical==300);
  assert(zeroSequence==7 && originOffset==300 && timer.status().position-originOffset==300);
  move(2,0,300);run(5000);assert(positionMove.state()==AxisPositionMove::State::Arrived && physical==0 && zeroSequence==7);
  run(1000);assert(zeroSequence==7); // Arrival exactly on the sensor must not re-zero later.
  puts("PASS crossing/arriving at home keeps the frozen coordinate reference");

  fresh();arm();reference();move(1,0);assert(positionMove.state()==AxisPositionMove::State::Arrived && timer.status().total==0);
  puts("PASS zero-distance request does not generate a pulse");
}
