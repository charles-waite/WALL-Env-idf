#pragma once

#include <cstdint>

enum class OledPage { None, Readings, CommissioningQr, Bitmap };

class OledFrameCache {
public:
  bool needs_refresh(OledPage page, uint32_t content) const
  {
    return page == OledPage::Readings || page != page_ || content != content_;
  }

  void record_transfer(OledPage page, uint32_t content, bool success)
  {
    page_ = success ? page : OledPage::None;
    content_ = content;
  }

  void invalidate() { page_ = OledPage::None; }

private:
  OledPage page_ = OledPage::None;
  uint32_t content_ = 0;
};

struct SolarDate {
  int year;
  int day_of_year;
  int utc_offset_min;

  bool operator==(const SolarDate &other) const
  {
    return year == other.year && day_of_year == other.day_of_year &&
           utc_offset_min == other.utc_offset_min;
  }
};

struct SunTimes {
  int sunrise_min;
  int sunset_min;
};

class SolarScheduleCache {
public:
  template <typename Calculate>
  const SunTimes *get(const SolarDate &date, Calculate calculate)
  {
    if (!valid_ || !(date == date_)) {
      valid_ = calculate(times_);
      if (!valid_) {
        return nullptr;
      }
      date_ = date;
    }
    return &times_;
  }

private:
  bool valid_ = false;
  SolarDate date_{};
  SunTimes times_{};
};
