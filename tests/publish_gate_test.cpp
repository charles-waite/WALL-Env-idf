#include "drivers/publish_gate.h"

#include <cassert>

int main()
{
  PublishGate temperature;
  PublishGate humidity;

  assert(temperature.allow(0));
  assert(!temperature.allow(0));
  assert(humidity.allow(2000));
  assert(!temperature.allow(29999));
  assert(temperature.allow(30000));
  assert(!humidity.allow(31999));
  assert(humidity.allow(32000));
  assert(temperature.allow(90000));
  assert(!temperature.allow(90001));
  assert(!temperature.allow(119999));
  assert(temperature.allow(120000));
}
