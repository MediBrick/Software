#pragma once

#include <stdint.h>

class SpirometerVolume {
public:
  enum class State : uint8_t { Idle, Armed, Measuring, Complete, Interrupted };

  void arm();
  void cancel();
  void finish();
  void interrupt();
  void checkGap(uint32_t nowUs);
  void update(uint32_t timeUs, float flowSlm);

  State state() const { return state_; }
  bool hasVolume() const;
  double inhaledStandardLiters() const { return inhaled_; }
  double exhaledStandardLiters() const { return exhaled_; }
  double tidalStandardLiters() const;

private:
  void integrate(float from, float to, uint32_t deltaUs);

  State state_ = State::Idle;
  bool havePrevious_ = false;
  bool quiet_ = false;
  uint32_t previousUs_ = 0;
  uint32_t quietSinceUs_ = 0;
  float previousFlow_ = 0;
  double inhaled_ = 0;
  double exhaled_ = 0;
};
