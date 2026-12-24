// DTU 34765, Group 13. Verbatim selections from Luna44_Rolling_Corners/basebot_9.ino.
// Range labels added for this portfolio. See NOTICE.txt for the DTU base firmware.

// Original lines 106–111
constexpr float rollingSpeedScale = 1.00f; // 0.85 for a slower comparison; range (0, 1]
int rollingIndex = 0;
float peakNominalDistance = 0.0f;
float minBlendVelocity[2] = {0.0f, 0.0f};
bool blendMeasured[2] = {false, false};
static_assert(rollingSpeedScale > 0 && rollingSpeedScale <= 1, "Invalid rolling speed scale");

// Original lines 1709–1791
// Evaluate only neighbouring segments of the ordered reference. This preserves
// progress through the long loop even when the two lanes are close together.
void planRollingRoute()
{
  const int first = rollingIndex > 3 ? rollingIndex-3 : 0;
  const int last = rollingIndex+6 < rollCount-1 ? rollingIndex+6 : rollCount-2;
  float bestDistance2 = 1e20f;
  float fraction = 0.0f;
  int best = rollingIndex;
  for (int j=first; j<=last; ++j) {
    const RollPoint &a = rollPath[j], &b = rollPath[j+1];
    const float dx = b.x-a.x, dy = b.y-a.y;
    const float u = limitValue(((pose[0]-a.x)*dx+(pose[1]-a.y)*dy)/(dx*dx+dy*dy), 0, 1);
    const float ex = pose[0]-(a.x+u*dx), ey = pose[1]-(a.y+u*dy);
    const float d2 = ex*ex+ey*ey;
    if (d2 < bestDistance2) { bestDistance2 = d2; best = j; fraction = u; }
  }
  rollingIndex = best;
  const RollPoint &a = rollPath[best], &b = rollPath[best+1];
  pathProgress = a.s+fraction*(b.s-a.s);
  pathRemaining = rollingBounds[5]-pathProgress;
  const bool entry = pathProgress < rollingBounds[1];
  const bool exitLane = pathProgress >= rollingBounds[4];
  const bool blend = !entry && !exitLane &&
      (pathProgress < rollingBounds[2] || pathProgress >= rollingBounds[3]);
  const int next = entry ? StateEntry : (exitLane ? StateExit : StateArc);
  if (state != next) {
    // A rolling boundary only changes the log phase. Carry feedback, stall
    // timers and tracking-fault persistence across the boundary.
    recordPhaseDuration();
    state = next;
    phaseStartTime = time_sec;
  }
  segmentType = blend ? 4 : (next == StateArc ? 3 : 1);
  referenceX = a.x+fraction*(b.x-a.x);
  referenceY = a.y+fraction*(b.y-a.y);
  headingReference = a.heading+fraction*(b.heading-a.heading);
  pathCrossError = -sinf(headingReference)*(pose[0]-referenceX)
                  + cosf(headingReference)*(pose[1]-referenceY);
  const float headingError = wrapAngle(headingReference-gyroHeading);
  if (!trackingOK(sqrtf(bestDistance2),headingError)) return;
  float &peak = entry ? peakEntryCrossError : (exitLane ? peakExitCrossError : peakArcCrossError);
  peak = fmaxf(peak,fabsf(pathCrossError));

  const float curvature = a.curvature+fraction*(b.curvature-a.curvature);
  const float dx = pose[0]-circleCenterX, dy = pose[1]-circleCenterY;
  const float entryX = limitValue(pose[0],0,routeEntryLength);
  const float exitX = limitValue(pose[0],routeEntryLength-routeExitLength,routeEntryLength);
  float nominalDistance = fminf(pointDistance(pose[0],pose[1],entryX,0),
                                pointDistance(pose[0],pose[1],exitX,routeLaneGap));
  // Only the long CCW arc belongs to the route; its endpoints also lie on the lines.
  if (fabsf(atan2f(dy,dx)) <= -entryPhi)
    nominalDistance = fminf(nominalDistance,fabsf(sqrtf(dx*dx+dy*dy)-routeRadius));
  peakNominalDistance = fmaxf(peakNominalDistance,nominalDistance);
  if (blend) {
    const int join = pathProgress < rollingBounds[2] ? 0 : 1;
    if (!blendMeasured[join] || poseVel[0] < minBlendVelocity[join])
      minBlendVelocity[join] = poseVel[0];
    blendMeasured[join] = true;
  }
  float cap = a.speed+fraction*(b.speed-a.speed);
  float speedFF = desiredValue;
  if (segmentType == 3) {
    cap = circleSpeed.command(cap,tableArcCap,pathProgress-rollingBounds[2],
        rollingBounds[3]-pathProgress,pathCrossError,poseVel[1],gyroTurnrate,poseVel[0],turnTs);
    speedFF = arcFeedforwardSpeed(desiredValue,poseVel[0]);
  }
  cap *= rollingSpeedScale;
  velocityTarget = segmentVelocityTarget(pathRemaining,cap,finalDistanceTrigger);

  float crossGain = lateralGain*fmaxf(desiredValue,0.0f);
  float headingGain = pathHeadingGain();
  if (exitLane) {
    // Correct lateral displacement while distance is available. As the
    // final coast approaches, steer for the specified parking orientation.
    const float laneWeight = limitValue(pathRemaining/0.18f,0,1);
    crossGain *= laneWeight;
    headingGain += (1-laneWeight)*fmaxf(0,4.5f-headingGain);
  }
  setYawTarget(speedFF*curvature+headingGain*headingError-crossGain*pathCrossError);
  if (exitLane && (pathRemaining <= finalDistanceTrigger || finalCaptureReady()))
    setPhase(StateExitSettle);
}
