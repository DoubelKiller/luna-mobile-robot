// DTU 34765, Group 13. Verbatim selections from Luna44_Stop_Pivot/basebot_9.ino.
// Range labels added for this portfolio. See NOTICE.txt for the DTU base firmware.

// Original lines 56–63
const uint32_t sampleTimeUs = 500; // desired sample time in us
const float ts = sampleTimeUs * 1e-6f; // sample time in seconds
const uint32_t turnSampleTimeUs = 10000;
const uint32_t turnEvery = turnSampleTimeUs / sampleTimeUs;
const float turnTs = turnSampleTimeUs * 1e-6f;
static_assert(turnSampleTimeUs % sampleTimeUs == 0,
              "Turnrate sample time must be a multiple of the main sample time");
static_assert(turnEvery > 0, "Invalid turnrate control divider");

// Original lines 250–257
const float turnKp = 0.5f;
const float turnTi = 0.2f;
const float turnKi = turnKp / turnTi; // 2.5
// Wheel references already define a nominal yaw rate. Feed that rate directly
// to the wheel mixer; the existing PI corrects the measured yaw error.
const float turnFeedforwardGain = 1.0f;
const float headingGainReferenceSpeed = 0.25f;
const float maximumPathHeadingKp = 5.00f;

// Original lines 275–280
const float velocityKp = 0.02101072f;
const float velocityKi = 0.19528027f;
const float motorVoltageLimit = 8.0f;
// Bound on the turn PI output before the wheel mixer.
const float turnCommandLimit = 3.8f;  // rad/s before the B/2 wheel mixer
const float pivotTurnCommandLimit = 4.6f;

// Original lines 649–746
float limitValue(float value, float low, float high)
{
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

// Reusable Tustin integrator; the caller owns its input and output history.
float integrateTustin(float input, float previousInput, float previousOutput)
{
  return previousOutput + ts * (input + previousInput) / 2.0f;
}

struct VelocityPI
{
  float integral = 0.0f;
  float previousError = 0.0f;
  bool limitedHigh = false;
  bool limitedLow = false;

  void reset()
  {
    integral = 0.0f;
    previousError = 0.0f;
    limitedHigh = false;
    limitedLow = false;
  }

  float update(float error, float feedforward)
  {
    const float candidateIntegral = integrateTustin(
        velocityKi * error, velocityKi * previousError, integral);
    const float increment = candidateIntegral - integral;
    const float candidateVoltage = feedforward + velocityKp * error + candidateIntegral;

    // Freeze integration only when it would push the saturated output farther out.
    const bool pushesHigh = candidateVoltage > motorVoltageLimit && increment > 0.0f;
    const bool pushesLow = candidateVoltage < -motorVoltageLimit && increment < 0.0f;
    if (!pushesHigh && !pushesLow)
      integral = limitValue(candidateIntegral, -motorVoltageLimit, motorVoltageLimit);

    previousError = error;
    const float requestedVoltage = feedforward + velocityKp * error + integral;
    limitedHigh = requestedVoltage >= motorVoltageLimit;
    limitedLow = requestedVoltage <= -motorVoltageLimit;
    return limitValue(requestedVoltage, -motorVoltageLimit, motorVoltageLimit);
  }
};

VelocityPI leftPI;
VelocityPI rightPI;

struct TurnratePI
{
  float integral = 0.0f;
  float previousError = 0.0f;
  float error = 0.0f;
  float output = 0.0f;
  float measured = 0.0f;
  bool limited = false;

  void reset()
  {
    integral = 0.0f;
    previousError = 0.0f;
    error = 0.0f;
    output = 0.0f;
    measured = 0.0f;
    limited = false;
  }

  void update(float reference, float measured,
              bool blockIncrease, bool blockDecrease, float commandLimit)
  {
    this->measured = measured;
    error = reference - measured;
    // Tustin: I[k] = I[k-1] + Ki*Ts/2 * (e[k] + e[k-1]).
    // With this trial, Ki*Ts/2 = 0.0125 at Ts = 0.01 s.
    const float candidateIntegral = integral +
        turnKi * turnTs * (error + previousError) / 2.0f;
    const float increment = candidateIntegral - integral;
    const float candidateOutput = turnFeedforwardGain*reference + turnKp*error + candidateIntegral;

    // Directional clamping accounts for the last wheel-PI voltage limits.
    // Increasing u asks for a faster right wheel and a slower left wheel.
    const bool pushesHigh =
        (candidateOutput > commandLimit || blockIncrease) && increment > 0.0f;
    const bool pushesLow =
        (candidateOutput < -commandLimit || blockDecrease) && increment < 0.0f;
    if (!pushesHigh && !pushesLow)
      integral = limitValue(candidateIntegral, -commandLimit, commandLimit);

    previousError = error;
    const float requested = turnFeedforwardGain*reference + turnKp*error + integral;
    output = limitValue(requested, -commandLimit, commandLimit);
    limited = requested >= commandLimit || requested <= -commandLimit;
  }
};
