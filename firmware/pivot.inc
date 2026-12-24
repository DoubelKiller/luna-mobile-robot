// DTU 34765, Group 13. Verbatim selections from Luna44_Stop_Pivot/basebot_9.ino.
// Range labels added for this portfolio. See NOTICE.txt for the DTU base firmware.

// Original lines 91–93
const float pivotCruiseRate = 4.0f; // bound on quintic feedforward speed
const float pivotProfileAcceleration = 18.0f;
const float pivotProfileJerk = 300.0f;

// Original lines 95–95
const float pivotTrackingKp = 3.00f;

// Original lines 99–101
const float pivotFeedbackLimit = 0.45f;
const float pivotRestTurnrate = 0.10f;
const float pivotRestReference = 0.12f;

// Original lines 130–130
const float pivotStopHeadingTolerance = 0.05235988f; // 3 degrees, intermediate pivots only

// Original lines 133–133
const float stoppedVelocity = 0.015f;

// Original lines 1280–1299
float quinticProgress(float fraction)
{
  const float u = limitValue(fraction,0.0f,1.0f);
  return u*u*u*(10.0f+u*(-15.0f+6.0f*u));
}

float quinticVelocity(float fraction)
{
  const float u = limitValue(fraction,0.0f,1.0f);
  return 30.0f*u*u*(1.0f-u)*(1.0f-u);
}

float pivotDurationForAngle(float angle)
{
  const float distance = fabsf(angle);
  const float speedTime = 1.875f*distance/pivotCruiseRate;
  const float accelerationTime = sqrtf(5.7735027f*distance/pivotProfileAcceleration);
  const float jerkTime = cbrtf(60.0f*distance/pivotProfileJerk);
  return fmaxf(0.15f,fmaxf(speedTime,fmaxf(accelerationTime,jerkTime)));
}

// Original lines 1493–1532
void planPivot(float target)
{
  segmentType = 2;
  velocityTarget = 0.0f;
  referenceX = pivotX; referenceY = pivotY;
  const float error = target-gyroHeading;
  pathCrossError = pointDistance(pose[0],pose[1],pivotX,pivotY);
  pathRemaining = 0.0f;
  pathProgress = 0.0f;
  if (fabsf(error) > finalPi || pathCrossError > maximumCrossTrackError) {
    failMission(OutcomeTracking);
    return;
  }
  const float elapsed = fmaxf(0.0f,time_sec-phaseStartTime);
  if (elapsed > pivotProfileDuration+settledStateTimeout) {
    failMission(OutcomeEndpoint);
    return;
  }
  const float fraction = limitValue(elapsed/pivotProfileDuration,0.0f,1.0f);
  const float angle = target-pivotProfileStartHeading;
  headingReference = pivotProfileStartHeading+angle*quinticProgress(fraction);
  const float feedforward = angle/pivotProfileDuration*quinticVelocity(fraction);
  const float correction = limitValue(pivotTrackingKp*(headingReference-gyroHeading),
      -pivotFeedbackLimit,pivotFeedbackLimit);
  // After the timed motion, avoid repeated tiny corrections within the
  // existing accepted pivot angle. First wait for low actual yaw velocity.
  if (elapsed >= pivotProfileDuration && fabsf(error) <= pivotStopHeadingTolerance)
    setYawTarget(0.0f);
  else
    setYawTarget(feedforward+correction);
}

bool pivotReadyForRest(float target)
{
  return time_sec-phaseStartTime >= pivotProfileDuration &&
      fabsf(target-gyroHeading) <= pivotStopHeadingTolerance &&
      fabsf(filteredGyroTurnrate) < pivotRestTurnrate &&
      fabsf(desiredTurnrate) < pivotRestReference &&
      fabsf(poseVel[0]) < stoppedVelocity;
}
