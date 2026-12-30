#ifndef MOVEMENT_H
#define MOVEMENT_H

#include "PeanutKingDef.h"
#include "utils/Converter.h"
#include "utils/PIDController.h"

/**
 * Wheel speeds computed for each physical position (position-based).
 * Mapping to actual motor ports is handled by the caller (V4 wrapper).
 */
struct WheelSpeeds {
  int16_t rightFront;  // RightFront
  int16_t rightBack;   // RightBack
  int16_t leftBack;    // LeftBack
  int16_t leftFront;   // LeftFront
};

class Movement
{
  friend class PeanutKingSoccerV4;   // Only PeanutKingSoccerV4 may construct this module

  /**
   * Constructor (accessible only to the friend PeanutKingSoccerV4)
   */
  Movement();

  struct MoveVector {
    float forward;
    float right;
  };

  /**
   * Compass correction rotation. Sets `stopMove` when the heading error is
   * beyond 90° so the caller should zero the translation.
   */
  float _compassRotation(float compassReading, bool &stopMove);

  /**
   * Blend the requested (forward, right) vector with the white-line slow-down
   * and inward reverse vector. `whitePct` is 0-100 per position
   * (Front, Right, Back, Left), 0 = no white.
   */
  MoveVector _guard(float forward, float right, const int16_t whitePct[4]) const;

  /** Convert an angle (degrees, already converted) and speed into a (forward, right) vector. */
  MoveVector _angleToVector(float angle, float speed) const;

  /** Convert a (forward, right) vector + rotation into wheel speeds. */
  WheelSpeeds _vectorToWheels(float forward, float right, float rotation) const;

public:

  // --- Tuning parameters (public) ---

  /** Compass dead zone for rotation correction. Small errors below this are ignored. */
  float compassDeadZone = 0.02f;

  /** Minimum rotation speed. When PID correction is smaller than this, clamp to it. */
  float minRotateSpeed = 60.0f;

  /** Reverse speed when entering the reverse zone (strengthPct >= strengthSplitPct). */
  int16_t escapeSpeedMin = 80;

  /** Escape speed at strengthPct 100 (white line). */
  int16_t escapeSpeedMax = 200;

  /** Minimum movement speed in PWM while slowing down before the white line. */
  int16_t softMinSpeed = 75;

  /** Slow-down curve exponent. >1 = slows down earlier, 1 = linear. */
  float slowCurvePower = 2.7f;

  /** strengthPct where movement stops and reverse starts. */
  int16_t strengthSplitPct = 60;

  // --- Motion computation (returns WheelSpeeds, does NOT drive motors) ---

  /**
   * Compute wheel speeds at angle with speed and rotation
   * `mAngle`  - Movement angle `(0-360°)`
   * `mSpeed`  - Movement speed `(0-255)`
   * `rotate`  - Rotation speed `(-255 to +255)`, positive=`CW`, negative=`CCW`
   *
   * `Returns` - Wheel speeds for each wheel
   */
  WheelSpeeds byAngle(float mAngle, float mSpeed, float rotate);

  /**
   * Compute wheel speeds with compass correction
   * `mAngle`          - Movement angle `(0-360°)`
   * `mSpeed`          - Movement speed `(0-255)`
   * `compassReading`  - Current compass heading `(0-360°)`
   * 
   * `Returns` - Wheel speeds for each wheel
   */
  WheelSpeeds withCorr(float mAngle, float mSpeed, float compassReading);

  /**
   * Compute wheel speeds to prevent moving out of bounds
   * `mAngle`    - Movement angle `(0-360°)`
   * `mSpeed`    - Movement speed `(0-255)`
   * `whitePct`  - White-line strength percent 0-100 per position (Front, Right, Back, Left)
   *
   * `Returns` - Wheel speeds that prevent out-of-bounds movement
   */
  WheelSpeeds outBoundPrevent(float mAngle, float mSpeed, const int16_t whitePct[4]);

  /**
   * Compute wheel speeds with compass correction and out-of-bounds prevention
   * `mAngle`          - Movement angle `(0-360°)`
   * `mSpeed`          - Movement speed `(0-255)`
   * `compassReading`  - Current compass heading `(0-360°)`
   * `whitePct`        - White-line strength percent 0-100 per position (Front, Right, Back, Left)
   *
   * `Returns` - Wheel speeds that combine compass correction and out-of-bounds prevention
   */
  WheelSpeeds correctedMove(float mAngle, float mSpeed, float compassReading, const int16_t whitePct[4]);

  /** Movement coordinate system, adjustable via converter */
  Converter converter;

  /** Compass correction PID controller */
  PIDController motorPID;
};

#endif // MOVEMENT_H
