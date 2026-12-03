#include "drivers/oled_cache.h"

#include <cassert>

int main()
{
  OledFrameCache frames;
  assert(frames.needs_refresh(OledPage::CommissioningQr, 1));
  frames.record_transfer(OledPage::CommissioningQr, 1, true);
  assert(!frames.needs_refresh(OledPage::CommissioningQr, 1));
  assert(frames.needs_refresh(OledPage::CommissioningQr, 2));
  assert(frames.needs_refresh(OledPage::Bitmap, 1));
  frames.record_transfer(OledPage::Bitmap, 1, false);
  assert(frames.needs_refresh(OledPage::Bitmap, 1));
  frames.record_transfer(OledPage::Bitmap, 1, true);
  assert(!frames.needs_refresh(OledPage::Bitmap, 1));
  frames.invalidate();
  assert(frames.needs_refresh(OledPage::Bitmap, 1));
  frames.record_transfer(OledPage::Readings, 0, true);
  assert(frames.needs_refresh(OledPage::Readings, 0));
  assert(frames.needs_refresh(OledPage::Bitmap, 1));

  SolarScheduleCache solar;
  int calls = 0;
  auto calculate = [&](SunTimes &out) {
    out = {360 + calls++, 1080};
    return true;
  };
  assert(solar.get({126, 100, -480}, calculate)->sunrise_min == 360);
  assert(solar.get({126, 100, -480}, calculate)->sunrise_min == 360);
  assert(calls == 1);
  assert(solar.get({126, 100, -420}, calculate)->sunrise_min == 361);
  assert(solar.get({126, 101, -420}, calculate)->sunrise_min == 362);
  assert(solar.get({127, 101, -420}, calculate)->sunrise_min == 363);
  assert(!solar.get({127, 102, -420}, [](SunTimes &) { return false; }));
  assert(solar.get({127, 102, -420}, calculate)->sunrise_min == 364);
}
