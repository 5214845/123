#pragma once

#include <Arduino.h>
#include "led/LedController.h"

namespace navio {

class TourBoxWifiConfig {
 public:
  void begin();
  void poll();
  void setKeyPressed(uint8_t key, bool pressed);

 private:
  void handleRoot_();
  void handleState_();
  void handleUpdate_();

  LedController leds_;
  uint8_t accent_[3] = {255, 255, 255};
  uint8_t rgbMode_ = 7;
  bool ready_ = false;
};

extern TourBoxWifiConfig g_tourboxWifiConfig;

}  // namespace navio
