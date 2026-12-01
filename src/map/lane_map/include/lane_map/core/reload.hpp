// Deciding when a map has to be (re)loaded. Time is passed in.
#pragma once

#include <optional>
#include <string>
#include <utility>

namespace lane_map::core
{

// Load when the map is new or its text changed; after a failure, try again
// every `retry_period_s` until it works. The whole text is compared, because an
// edited map can keep its name and its length.
class ReloadTracker
{
public:
  explicit ReloadTracker(double retry_period_s) : retry_period_s_(retry_period_s) {}

  bool should_load(const std::string& name, const std::string& text, double now) const
  {
    if (!name_ || *name_ != name || text_ != text)
      return true;
    return !succeeded_ && now - attempted_at_ >= retry_period_s_;
  }

  void loaded(const std::string& name, std::string text, double now, bool succeeded)
  {
    name_ = name;
    text_ = std::move(text);
    attempted_at_ = now;
    succeeded_ = succeeded;
  }

private:
  double retry_period_s_;
  std::optional<std::string> name_;
  std::string text_;
  double attempted_at_ = 0;
  bool succeeded_ = false;
};

}  // namespace lane_map::core
