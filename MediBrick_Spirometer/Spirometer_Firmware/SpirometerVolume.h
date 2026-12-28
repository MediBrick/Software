#pragma once

#include <stdint.h>

class SpirometerVolume {
public:
  enum class State : uint8_t { Idle, Measuring, Held, Interrupted };

  struct Reading {
    double current;
    double maximum;
    double minimum;
    double tidal;
    bool hasBreath;
  };

  void start();
  void clear();
  void stop();
  void interrupt();
  void checkGap(uint32_t nowUs);
  void update(uint32_t timeUs, float flowSlm);

  State state() const { return state_; }
  Reading liters(double correctionFactor) const;

private:
  enum class Phase : uint8_t { Quiet, Inhale, Exhale };

  void resetSegment();
  void integrate(float from, float to, uint32_t deltaUs);
  void updatePhase(Phase direction, uint32_t timeUs);
  void trackExtreme(double volume);

  State state_ = State::Idle;
  bool havePrevious_ = false;
  uint32_t previousUs_ = 0;
  float previousFlow_ = 0;
  double current_ = 0;

  Phase phase_ = Phase::Quiet;
  Phase candidate_ = Phase::Quiet;
  uint32_t candidateSinceUs_ = 0;
  double phaseExtreme_ = 0;
  double inhaleMaximum_ = 0;
  bool haveInhale_ = false;
  double lastMaximum_ = 0;
  double lastMinimum_ = 0;
  bool hasBreath_ = false;
};
