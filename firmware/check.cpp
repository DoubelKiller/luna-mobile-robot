// New desktop harness for the original Group 13 control routines.
// All state below is synthetic. No Teensy board or hardware drivers are required.
#include <cstdint>
#include <cmath>
#include <iostream>
#include <stdexcept>
using std::uint32_t;
#include "settings.h"
#include "arc_control.h"
#define ROLL_TABLE_STORAGE
#include "rolling_100_quick.h"
#undef ROLL_TABLE_STORAGE

int state, segmentType;
float rawYawTarget, yawTarget, desiredValue, desiredTurnrate, trackingFaultSince = -1;
float gyroHeading, gyroTurnrate, filteredGyroTurnrate, pose[4], poseVel[2];
float time_sec, phaseStartTime, velocityTarget, referenceX, referenceY;
float pathCrossError, pathProgress, pathRemaining;
float pivotX, pivotY, pivotProfileDuration, pivotProfileStartHeading;
float peakEntryCrossError, peakArcCrossError, peakExitCrossError;
bool yawReferenceLimited;
struct ControllerFault : std::runtime_error {
  int outcome;
  explicit ControllerFault(int value)
      : std::runtime_error("Controller fault"), outcome(value) {}
};
void failMission(int outcome) { throw ControllerFault(outcome); }
void recordPhaseDuration() {}
void setPhase(int phase) { state = phase; }
bool finalCaptureReady() { return false; } // exercise the distance trigger only

#include "feedback.inc"
#include "guidance.inc"
#include "pivot.inc"
#include "rolling.inc"

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
bool closeTo(float a, float b, float eps = 1e-5f) { return std::fabs(a-b) <= eps; }

void feedbackChecks() {
  check(turnEvery == 20 && closeTo(ts,0.0005f) && closeTo(turnTs,0.01f), "Sample timing");
  for (const float dir : {-1.0f,1.0f}) {
    VelocityPI wheel;
    wheel.update(dir * 10,0);
    check(closeTo(wheel.integral,dir*0.00048820f,1e-7f),"First Tustin update");
    const float saved=wheel.integral;
    for (int j=0;j<100;++j) {
      check(wheel.update(dir*500,0)==dir*8,"Wheel voltage limit");
      check(wheel.integral==saved,"Wheel windup");
    }
    wheel.reset();
    check(wheel.update(0,0)==0,"Wheel reset");
    TurnratePI turn;
    turn.update(dir,0,dir>0,dir<0,turnCommandLimit);
    check(turn.integral==0,"Directional block");
    turn.reset();
    turn.update(dir,0,dir<0,dir>0,turnCommandLimit);
    check(closeTo(turn.output,dir*1.5125f),"Turn-rate feedforward and PI");
  }
  std::cout << "PASS  PI timing, bidirectional limits and integration\n";
}

void saturationRecoveryChecks() {
  for (const float dir : {-1.0f,1.0f}) {
    VelocityPI wheel;
    // Build up an integral term with room to spare, then raise feedforward
    // to the voltage limit. The error now pushes farther into saturation.
    for (int i=0;i<100;++i) wheel.update(dir*100,0);
    const float saved=wheel.integral;
    const float rail=dir*motorVoltageLimit;
    check(dir*saved>0 && !wheel.limitedHigh && !wheel.limitedLow,"PI preload");
    check(wheel.update(dir*10,rail)==rail && wheel.integral==saved,"PI freeze");

    // The first reversed sample cancels the last one in the Tustin average.
    check(wheel.update(-dir*10,rail)==rail && wheel.integral==saved,"PI reversal");
    check(wheel.update(-dir*10,rail)==rail,"PI still clipped during recovery");
    check(closeTo(wheel.integral,saved-dir*10*velocityKi*ts,1e-6f),"PI unwind");
    check(wheel.limitedHigh==(dir>0) && wheel.limitedLow==(dir<0),"PI rail flags");

    float command=rail;
    for (int i=0;i<800;++i) command=wheel.update(-dir*10,rail);
    check(dir*command>0 && dir*command<motorVoltageLimit,"PI release");
    check(!wheel.limitedHigh && !wheel.limitedLow,"PI flags cleared");
  }
  std::cout << "PASS  wheel PI recovery from both voltage limits\n";
}

void pivotChecks() {
  state=StateEntryPivot;
  const float angle=std::asin(0.15f/0.49f)-finalPi/2;
  check(closeTo(angle,entryTangent),"Entry geometry");
  pivotProfileDuration=pivotDurationForAngle(angle);
  check(closeTo(pivotProfileDuration,0.636f,0.002f),"Pivot duration");
  pivotX=pose[0]=routeEntryLength;
  for (int i=0;i<=100;++i) {
    const double u=i/100.0;
    const double f=10*std::pow(u,3)-15*std::pow(u,4)+6*std::pow(u,5);
    time_sec=static_cast<float>(u)*pivotProfileDuration;
    gyroHeading=static_cast<float>(angle*f);
    planPivot(entryTangent);
    check(velocityTarget==0 && closeTo(headingReference,gyroHeading),"Pivot progress");
    const double rate=angle*30*u*u*(1-u)*(1-u)/pivotProfileDuration;
    check(closeTo(yawTarget,static_cast<float>(rate)),"Pivot rate");
    check(pivotReadyForRest(entryTangent)==(i==100),"Pivot time gate");
  }
  filteredGyroTurnrate=0.11f;
  check(!pivotReadyForRest(entryTangent),"Pivot motion gate");
  filteredGyroTurnrate=0;
  std::cout << "PASS  101 ideal pivot samples, duration " << pivotProfileDuration << " s\n";
}

void policyChecks() {
  ArcSpeedControl policy;
  const auto step=[&](float err, float along=1.2f) {
    return policy.command(0.95f,0.95f,along,1.2f,err,0,0,1.0f,turnTs);
  };
  check(closeTo(step(0,0.1f),0.95f),"Arc entrance speed");
  check(closeTo(step(0),1.05f),"Middle speed");
  step(0.04f);
  check(closeTo(step(0),1.05f),"Transient disturbance");
  for (int i=0;i<30;++i) step(0.04f);
  check(closeTo(step(0),0.82f),"Persistent limiter");
  policy.reset();
  check(closeTo(step(0),1.05f),"Limiter reset");
  std::cout << "PASS  arc cap and persistent speed reduction\n";
}

void rollingChecks() {
  static_assert(rollCount==677 && LUNA_PRESET==2 && LUNA_CORNER_TRIM_MM==100);
  state=StateEntry;
  bool seenEntry=false,seenExit=false;
  for (int i=0;i<rollCount;++i) {
    const auto& p=rollPath[i];
    if (i) check(p.s>rollPath[i-1].s,"Increasing station");
    pose[0]=p.x; pose[1]=p.y; gyroHeading=p.heading;
    poseVel[0]=desiredValue=p.speed;
    poseVel[1]=gyroTurnrate=p.speed*p.curvature;
    planRollingRoute();
    check(closeTo(pathProgress,p.s) && closeTo(pathCrossError,0),"Path projection");
    check(closeTo(rawYawTarget,p.speed*p.curvature),"Curvature feedforward");
    if (segmentType==4) {
      check(velocityTarget>0,"Moving through blend");
      if (p.s<rollingBounds[2]) seenEntry=true;
      else seenExit=true;
    }
  }
  check(seenEntry && seenExit,"Both blends visited");
  check(state==StateExitSettle && velocityTarget==0,"Final stop request");
  check(closeTo(peakNominalDistance,0.019574f),"Table-node distance to marking");
  std::cout << "PASS  " << rollCount << " ideal R2 projections over " << pathProgress
            << " m, peak table point offset from marking " << peakNominalDistance*1000 << " mm\n";
}

// The reference between stored points is piecewise linear. Compare the denser
// geometric sample with the table nodes. Neither run models vehicle motion.
void interpolatedChecks() {
  rollingIndex=0;
  state=StateEntry;
  peakNominalDistance=0;
  circleSpeed.reset();
  for (int i=1;i<rollCount;++i) {
    const auto& a=rollPath[i-1];
    const auto& b=rollPath[i];
    for (int j=(i==1?0:1);j<=100;++j) {
      const float u=j/100.0f;
      pose[0]=a.x+u*(b.x-a.x);
      pose[1]=a.y+u*(b.y-a.y);
      gyroHeading=a.heading+u*(b.heading-a.heading);
      poseVel[0]=desiredValue=a.speed+u*(b.speed-a.speed);
      poseVel[1]=gyroTurnrate=desiredValue*(a.curvature+u*(b.curvature-a.curvature));
      planRollingRoute();
      check(closeTo(pathProgress,a.s+u*(b.s-a.s)) && closeTo(pathCrossError,0),"Interpolated projection");
    }
  }
  check(closeTo(peakNominalDistance,0.021404f),"Interior distance to marking");
  std::cout << "PASS  " << (rollCount-1)*100+1 << " interpolated poses, peak sampled reference offset "
            << peakNominalDistance*1000 << " mm\n";
}

// Exercise the tracking guard directly, without motors or a physical clock.
void trackingTimeoutChecks() {
  check(closeTo(maximumCrossTrackError, 0.12f) &&
        closeTo(maximumPathHeadingError, 1.0f) &&
        closeTo(trackingFaultDelay, 0.40f), "Unexpected tracking thresholds");
  for (const float dir : {-1.0f, 1.0f}) {
    for (const bool heading : {false, true}) {
      const float x = heading ? 0.0f : dir * 0.13f;
      const float h = heading ? dir * 1.1f : 0.0f;
      trackingFaultSince = -1.0f;
      time_sec = 0.0f;
      check(trackingOK(dir * 0.12f, dir * 1.0f) && trackingFaultSince < 0,
            "An error exactly on a limit must be accepted");
      check(trackingOK(x, h), "Short excursion");
      time_sec = 0.39f;
      check(trackingOK(x, h), "Early tracking fault");
      time_sec = 0.40f;
      check(trackingOK(0, 0) && trackingFaultSince < 0,
            "Returning to the path must reset the timer");
      time_sec = 1.0f;
      check(trackingOK(x, h), "Second excursion must start a new timer");
      time_sec = 1.39f;
      check(trackingOK(x, h), "Second excursion still below timeout");
      time_sec = 1.41f;
      bool tripped = false;
      try {
        trackingOK(x, h);
      } catch (const ControllerFault& fault) {
        check(fault.outcome == OutcomeTracking, "Wrong mission outcome");
        tripped = true;
      }
      check(tripped, "Persistent tracking error did not trigger a fault");
    }
  }
  trackingFaultSince = -1.0f;
  time_sec = 0.0f;
  std::cout << "PASS  tracking limits, recovery and timeout in both directions\n";
}

int main() {
  prepareRouteGeometry();
  check(geometryValid,"Route geometry");
  feedbackChecks();
  saturationRecoveryChecks();
  pivotChecks();
  policyChecks();
  rollingChecks();
  interpolatedChecks();
  trackingTimeoutChecks();
}
