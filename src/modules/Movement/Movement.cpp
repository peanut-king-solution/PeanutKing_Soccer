#include "Movement.h"

Movement::Movement() :
  converter(),              // initialize the converter instance
  motorPID(150.0, 0.0, 1.0) // initialize the PID controller
{
}

WheelSpeeds Movement::byAngle(float mAngle, float mSpeed, float rotate)
{
  // constrain speed to valid range (0-255)
  mSpeed = constrain(mSpeed, 0.0f, 255.0f);

  // convert the angle to the robot's coordinate system
  mAngle = converter.convert(mAngle);

  // vector decomposition for omni wheels (MotorId order: M1=RF, M2=RB, M3=LB, M4=LF)
  float mc[4];  // motor speeds for each wheel
  mc[0] = -mSpeed * cos((mAngle + 45.0) * pi / 180.0);  // RF
  mc[1] = -mSpeed * sin((mAngle + 45.0) * pi / 180.0);  // RB = -LF
  mc[2] = -mc[0];                                       // LB = -RF
  mc[3] = -mc[1];                                       // LF = -RB

  WheelSpeeds ws = {0, 0, 0, 0}; // (RF, RB, LB, LF)
  ws.rightFront = (int16_t)constrain(mc[0] + rotate, -255.0f, 255.0f);
  ws.rightBack  = (int16_t)constrain(mc[1] + rotate, -255.0f, 255.0f);
  ws.leftBack   = (int16_t)constrain(mc[2] + rotate, -255.0f, 255.0f);
  ws.leftFront  = (int16_t)constrain(mc[3] + rotate, -255.0f, 255.0f);
  return ws;
}

float Movement::_compassRotation(float compassReading, bool &stopMove)
{
  // normalize the compass reading to -180 to 180
  compassReading = converter.normalize(compassReading + 180.0f) - 180.0f;
  float rotationScale = -(compassReading / 180.0f); // scale the rotation to [-1, 1]
  stopMove = false;

  // Apply a dead zone for small rotation errors to prevent oscillation
  if (fabsf(rotationScale) < compassDeadZone) {
    return 0.0f;  // no rotation needed
  }
  // if the compass reading is within the range of -90 to 90 degrees,
  // apply a rotation correction based on the PID controller output
  if (fabsf(compassReading) < 90.0f) {
    float rotation = this->motorPID.update(-rotationScale);
    rotation = constrain(rotation, -255.0f, 255.0f);
    if (fabsf(rotation) < minRotateSpeed) {
      rotation = minRotateSpeed * ((rotation > 0.0f) ? 1.0f : -1.0f);
    }
    return rotation;
  }
  // if the compass reading is outside the range of -90 to 90 degrees,
  // apply a maximum rotation speed in the appropriate direction
  // and stop the translation
  stopMove = true;
  float sign = (rotationScale > 0.0f) ? 1.0f : ((rotationScale < 0.0f) ? -1.0f : 0.0f);
  return 255.0f * sign;
}

Movement::MoveVector Movement::_angleToVector(float angle, float speed) const
{
  float rad = angle * DEG_TO_RAD;
  return {speed * cosf(rad), speed * sinf(rad)};
}

WheelSpeeds Movement::_vectorToWheels(float forward, float right, float rotation) const
{
  const float k = 0.70710678f;
  float rightFront = (right - forward) * k;
  float rightBack  = (-forward - right) * k;
  float leftBack   = (forward - right) * k;
  float leftFront  = (forward + right) * k;

  // normalize so the largest wheel magnitude equals the vector magnitude
  float magnitude = constrain(sqrtf(forward * forward + right * right), 0.0f, 255.0f);
  float maxWheel = max(max(fabsf(rightFront), fabsf(rightBack)),
                       max(fabsf(leftBack), fabsf(leftFront)));
  float scale = (maxWheel > 0.0f) ? (magnitude / maxWheel) : 0.0f;
  float factor = (255.0f - fabsf(rotation)) / 255.0f;

  WheelSpeeds ws = {0, 0, 0, 0}; // (RF, RB, LB, LF)
  ws.rightFront = (int16_t)constrain(rightFront * scale * factor + rotation, -255.0f, 255.0f);
  ws.rightBack  = (int16_t)constrain(rightBack * scale * factor + rotation, -255.0f, 255.0f);
  ws.leftBack   = (int16_t)constrain(leftBack * scale * factor + rotation, -255.0f, 255.0f);
  ws.leftFront  = (int16_t)constrain(leftFront * scale * factor + rotation, -255.0f, 255.0f);
  return ws;
}

Movement::MoveVector Movement::_guard(float forward, float right, const int16_t whitePct[4]) const
{
  float reverseAmount[PositionCount] = {0, 0, 0, 0};
  float moveFactor = 1.0f;
  float requestedSpeed = sqrtf(forward * forward + right * right);
  float minMoveFactor = 0.0f;
  if (requestedSpeed > 0.0f) {
    minMoveFactor = (float)softMinSpeed / requestedSpeed;
    if (minMoveFactor > 1.0f) minMoveFactor = 1.0f;
  }

  // SensorPos order is Front, Right, Back, Left (0-3)
  for (uint8_t i = 0; i < PositionCount; i++) {
    int pct = constrain((int)whitePct[i], 0, 100);
    if (pct <= 0) continue;

    if (pct >= strengthSplitPct) {
      // reverse zone: reverse ramps from escapeSpeedMin to escapeSpeedMax
      int reverseZoneWidth = 100 - strengthSplitPct;
      float reverseRatio = (reverseZoneWidth > 0)
                               ? (float)(pct - strengthSplitPct) / (float)reverseZoneWidth
                               : 1.0f;
      float minEscapeSpeed = min((float)escapeSpeedMin, (float)escapeSpeedMax);
      float reverseSpeed = minEscapeSpeed + (escapeSpeedMax - minEscapeSpeed) * reverseRatio;
      reverseAmount[i] = reverseSpeed / escapeSpeedMax;
      moveFactor = 0.0f;
    }
    else {
      // slow zone: speed goes from requested speed down to softMinSpeed
      float cautionRatio = (float)pct / (float)strengthSplitPct;
      float slowFactor = minMoveFactor +
                         (1.0f - minMoveFactor) * powf(1.0f - cautionRatio, slowCurvePower);
      moveFactor = min(moveFactor, slowFactor);
    }
  }

  forward *= moveFactor;
  right *= moveFactor;

  // opposite sides cancel
  float inwardForward = reverseAmount[Back] - reverseAmount[Front];
  float inwardRight = reverseAmount[Left] - reverseAmount[Right];

  float reverseMagnitude = sqrtf(inwardForward * inwardForward + inwardRight * inwardRight);
  if (reverseMagnitude <= 0.0f) return {forward, right};

  float reverseScale = escapeSpeedMax;
  if (reverseMagnitude > 1.0f) reverseScale /= reverseMagnitude;

  return {forward + inwardForward * reverseScale, right + inwardRight * reverseScale};
}

WheelSpeeds Movement::withCorr(float mAngle, float mSpeed, float compassReading)
{
  mSpeed = constrain(mSpeed, 0.0f, 255.0f);
  MoveVector v = _angleToVector(converter.convert(mAngle), mSpeed);

  bool stopMove = false;
  float rotation = _compassRotation(compassReading, stopMove);
  if (stopMove) {
    v.forward = 0.0f;
    v.right = 0.0f;
  }
  return _vectorToWheels(v.forward, v.right, rotation);
}

WheelSpeeds Movement::outBoundPrevent(float mAngle, float mSpeed, const int16_t whitePct[4])
{
  MoveVector v = _angleToVector(converter.convert(mAngle), mSpeed);
  v = _guard(v.forward, v.right, whitePct);
  return _vectorToWheels(v.forward, v.right, 0.0f);
}

WheelSpeeds Movement::correctedMove(float mAngle, float mSpeed, float compassReading, const int16_t whitePct[4])
{
  MoveVector v = _angleToVector(converter.convert(mAngle), mSpeed);
  v = _guard(v.forward, v.right, whitePct);

  bool stopMove = false;
  float rotation = _compassRotation(compassReading, stopMove);
  if (stopMove) {
    v.forward = 0.0f;
    v.right = 0.0f;
  }
  return _vectorToWheels(v.forward, v.right, rotation);
}
