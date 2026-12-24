// DTU 34765, Group 13. Verbatim selections from Luna44_Stop_Pivot/basebot_9.ino.
// Range labels added for this portfolio. See NOTICE.txt for the DTU base firmware.

// Original lines 67–68
enum { ModeFullRoute = 0, ModeShortStraight = 1, ModeCornerTest = 2 };
const int missionMode = ModeFullRoute;

// Original lines 70–74
const float routeEntryLength = 1.08f;
const float routeExitLength = 1.58f;
const float routeRadius = 0.49f;
const float routeLaneGap = 0.30f;
const float arcExitExtraDistance = 0.010f; // along the circle, past the nominal lane join

// Original lines 90–90
const float terminalApproachSpeed = 0.055f; // retain the floor-tested terminal approach

// Original lines 94–94
const float pivotYawReferenceLimit = 4.0f;

// Original lines 104–104
const float forwardDeceleration = 1.30f;

// Original lines 108–108
const float velocityLagAllowance = 0.12f;

// Original lines 110–111
const float headingKp = 1.80f;
const float lateralGain = 10.00f;

// Original lines 114–114
const float yawReferenceLimit = 3.20f;

// Original lines 118–118
const float settledStateTimeout = 6.0f;

// Original lines 121–121
const float finalDistanceTrigger = 0.004f; // final exit only; not an accuracy guarantee

// Original lines 140–142
const float maximumCrossTrackError = 0.12f;
const float maximumPathHeadingError = 1.0f;
const float trackingFaultDelay = 0.40f;

// Original lines 146–160
enum {
  StateIdle = 0, StateCoast = 2, StateCalibrate = 10,
  StateEntry = 11, StateEntrySettle = 12,
  StateEntryPivot = 13, StateEntryPivotSettle = 14,
  StateArc = 15, StateArcSettle = 16,
  StateExitPivot = 17, StateExitPivotSettle = 18,
  StateExit = 19, StateExitSettle = 20
};
enum {
  OutcomeIdle = 0, OutcomeRunning = 1, OutcomeCompleted = 2,
  OutcomeUserStop = 3, OutcomeTimeout = 4, OutcomeCalibration = 5,
  OutcomeTracking = 6, OutcomeEndpoint = 7, OutcomeStall = 8,
  OutcomeSensor = 9, OutcomeTiming = 10, OutcomeGeometry = 11,
  OutcomeLogMemory = 12
};

// Original lines 162–171
const float finalPi = 3.14159265358979323846f;
const float exitPivotRightTrimDeg = 2.0f;
const float exitPivotHeadingTarget = finalPi-exitPivotRightTrimDeg*finalPi/180.0f;
float headingReference = 0.0f;
float circleCenterX = 0.0f, circleCenterY = 0.0f;
float entryPhi = 0.0f, exitPhi = 0.0f;
float arcStopTargetX = 0.0f, arcStopTargetY = 0.0f;
float entryTangent = 0.0f, exitTangent = 0.0f;
float arcLength = 0.0f;
bool geometryValid = false;

// Original lines 755–758
bool isPivotPhase(int phase)
{
  return phase == StateEntryPivot || phase == StateExitPivot;
}

// Original lines 1188–1199
float wrapAngle(float angle)
{
  while (angle > finalPi) angle -= 2.0f * finalPi;
  while (angle < -finalPi) angle += 2.0f * finalPi;
  return angle;
}

float pointDistance(float ax, float ay, float bx, float by)
{
  const float dx = ax-bx, dy = ay-by;
  return sqrtf(dx*dx+dy*dy);
}

// Original lines 1214–1234
void prepareRouteGeometry()
{
  geometryValid = routeRadius > routeLaneGap/2.0f && routeLaneGap > 0.0f &&
      routeEntryLength > 0.0f && routeExitLength > 0.0f &&
      missionMode >= ModeFullRoute && missionMode <= ModeCornerTest;
  if (!geometryValid) return;
  const float halfGap = routeLaneGap/2.0f;
  const float axialOffset = sqrtf(routeRadius*routeRadius-halfGap*halfGap);
  // Local frame: X is forward at Start, Y is left, heading is CCW-positive.
  // The return lane starts at the nominal join (entryLength,laneGap).
  // Extend only the circular segment and use its new endpoint for the pivot.
  circleCenterX = routeEntryLength+axialOffset;
  circleCenterY = halfGap;
  entryPhi = atan2f(-halfGap, -axialOffset);
  exitPhi = atan2f(halfGap, -axialOffset)+arcExitExtraDistance/routeRadius;
  arcStopTargetX = circleCenterX+routeRadius*cosf(exitPhi);
  arcStopTargetY = circleCenterY+routeRadius*sinf(exitPhi);
  entryTangent = entryPhi+finalPi/2.0f;
  exitTangent = exitPhi+finalPi/2.0f;
  arcLength = routeRadius*(exitPhi-entryPhi);
}

// Original lines 1369–1421
// Conservative cap from remaining = velocity*lag + velocity^2/(2*deceleration).
float brakingSpeed(float remaining, float deceleration, float lag, float margin)
{
  const float distance = fmaxf(0.0f, remaining-margin);
  const float al = deceleration*lag;
  return fmaxf(0.0f, sqrtf(al*al+2.0f*deceleration*distance)-al);
}

float approachValue(float current, float target, float maximumStep)
{
  return current+limitValue(target-current, -maximumStep, maximumStep);
}

void setYawTarget(float requested)
{
  const float limit = isPivotPhase(state) ? pivotYawReferenceLimit : yawReferenceLimit;
  rawYawTarget = requested;
  yawTarget = limitValue(requested,-limit,limit);
  yawReferenceLimited = fabsf(requested-yawTarget) > 1e-6f;
}

bool trackingOK(float crossError, float headingError)
{
  const bool outside = fabsf(crossError) > maximumCrossTrackError ||
      fabsf(headingError) > maximumPathHeadingError;
  if (!outside) {
    trackingFaultSince = -1.0f;
    return true;
  }
  if (trackingFaultSince < 0.0f) trackingFaultSince = time_sec;
  if (time_sec-trackingFaultSince >= trackingFaultDelay) {
    failMission(OutcomeTracking);
    return false;
  }
  return true;
}

float pathHeadingGain()
{
  // Preserve approximate outer-loop damping as the path speed increases.
  return fminf(maximumPathHeadingKp,
      headingKp*fmaxf(1.0f,fabsf(desiredValue)/headingGainReferenceSpeed));
}

float segmentVelocityTarget(float remaining, float cruise, float stopDistance)
{
  if (remaining <= stopDistance) return 0.0f;
  const float brakingCap = brakingSpeed(remaining,
      forwardDeceleration,velocityLagAllowance,stopDistance/2.0f);
  // The endpoint trigger latches zero motor voltage. Before that, maintain
  // a modest rolling approach instead of an arbitrarily small creep command.
  return fminf(cruise,fmaxf(terminalApproachSpeed,brakingCap));
}
