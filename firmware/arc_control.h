// Shared 100 Hz arc speed planner for Luna 44.
#pragma once
// 0: previous arc speed, 1: centre boost, 2: reactive limit, 3: persistent limit, 4: persistent limit after curve acquisition.
#ifndef LUNA_ARC_POLICY
#define LUNA_ARC_POLICY 2
#endif
#ifndef LUNA_CIRCLE_CM_S
#define LUNA_CIRCLE_CM_S 110
#endif
#ifndef LUNA_ARC_SPEED_FEEDBACK
#define LUNA_ARC_SPEED_FEEDBACK 0
#endif
static_assert(LUNA_ARC_POLICY >= 0 && LUNA_ARC_POLICY <= 4, "Invalid circle policy");
static_assert(LUNA_CIRCLE_CM_S >= 90 && LUNA_CIRCLE_CM_S <= 120, "Choose 90 to 120 cm/s");

struct ArcSpeedControl {
  float rateDifference = 0.0f;
  float peakDifference = 0.0f;
  float peakSpeed = 0.0f;
  float limitedSeconds = 0.0f;
  float learnedLimit = 1.20f;
  float poorGripSeconds = 0.0f;
  void reset() {
    rateDifference=peakDifference=peakSpeed=limitedSeconds=poorGripSeconds=0.0f;
    learnedLimit=1.20f;
  }

  float command(float planned, float approach, float along, float left, float radialError,
                float encoderRate, float gyroRate, float measuredSpeed, float dt) {
    const float requested = LUNA_CIRCLE_CM_S*0.01f;
    peakSpeed = fmaxf(peakSpeed,measuredSpeed);
    rateDifference += dt/(0.09f+dt)*(encoderRate-gyroRate-rateDifference);
    peakDifference = fmaxf(peakDifference,fabsf(rateDifference));
    if (LUNA_ARC_POLICY==0) return planned;
    // Reserve the acquisition and braking portions at each end. At the
    // worst 0.25 m/s boost the smooth transition also limits acceleration.
    const float u = fmaxf(0.0f,fminf(1.0f,(fminf(along,left)-0.50f)/0.55f));
    const float blend = u*u*(3.0f-2.0f*u);
    const float cap = fminf(requested,planned+blend*fmaxf(0.0f,requested-approach));
    if (LUNA_ARC_POLICY==1) return cap;
    if (LUNA_ARC_POLICY>=3) {
      // Require a persistent disagreement. Retain the learned ceiling for
      // this run so a short period of agreement cannot restart acceleration.
      const float acquisition = LUNA_ARC_POLICY==4 ? 0.35f : 0.0f;
      const float radialThreshold = LUNA_ARC_POLICY==4 ? 0.014f : 0.008f;
      const float evidence = fmaxf((fabsf(rateDifference)-0.085f)/0.16f,
                                   (fabsf(radialError)-radialThreshold)/0.016f);
      if (along>=acquisition && left>=acquisition && measuredSpeed>0.70f && evidence>0.0f)
        poorGripSeconds = fminf(0.25f,poorGripSeconds+dt);
      else
        poorGripSeconds = fmaxf(0.0f,poorGripSeconds-2.0f*dt);
      if (poorGripSeconds>=0.06f && evidence>0.0f) {
        const float severity=fminf(1.0f,evidence);
        // Reduce only. Never push a geometric cap upwards.
        learnedLimit=fmaxf(0.82f,fminf(learnedLimit,measuredSpeed+0.015f)-1.10f*severity*dt);
      }
      if (learnedLimit+0.02f<cap) limitedSeconds+=dt;
      return fminf(cap,learnedLimit);
    }
    // Differences in the yaw-rate estimates are an indication, not a
    // measurement of tyre slip. Only reduce an already calculated cap.
    const float mismatch = (fabsf(rateDifference)-0.18f)/0.30f;
    const float tracking = (fabsf(radialError)-0.008f)/0.016f;
    const float correction = fmaxf(0.0f,fminf(1.0f,fmaxf(mismatch,tracking)));
    const float adjusted = cap-correction*fmaxf(0.0f,cap-0.90f);
    if (adjusted+0.02f < cap) limitedSeconds+=dt;
    return adjusted;
  }
};

ArcSpeedControl circleSpeed;

float arcFeedforwardSpeed(float reference, float measured) {
  // Bound encoder noise in the optional feedforward correction.
  return reference+LUNA_ARC_SPEED_FEEDBACK*0.01f*
      fmaxf(-0.15f,fminf(0.15f,measured-reference));
}
