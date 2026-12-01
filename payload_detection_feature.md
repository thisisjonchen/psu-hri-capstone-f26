# Feature: Payload Pickup Detection (Vision + Telemetry Fusion)

## Goal
On-device estimate of P(payload attached), fusing two independent signals, used by the mission logic to decide: proceed, retry pickup, or abort.

## Approach

### 1. Telemetry signal (primary)
- When the payload is lifted, each drone carries extra weight. Hover throttle rises and vertical response slows.
- Inputs (from existing logs/topics): throttle/motor commands, battery voltage, IMU vertical acceleration (a_z), ToF altitude.
- Feature: voltage-normalized hover throttle, or a mass estimate m_hat ≈ T / (g + a_z), where T is thrust estimated from throttle and voltage.
- Classifier: threshold, logistic regression, or a shallow decision tree. Validate across flights, not within one flight.
- Measure only after climbing out of ground effect (more than a rotor diameter or two above the floor).

### 2. Vision signal (secondary)
- Binary CNN classifier (attached / not attached) on the onboard camera.
- Model: fine-tuned MobileNetV2 or MobileNetV3-Small, about 128–160 px input, exported to int8 TFLite. Runs at 1–5 Hz on the Pi 4 CPU.
- Data: record video in both states. Vary height, lighting, swing and background. Include hard negatives: payload on the ground below, hook close but not caught.
- Split train/val/test by recording session, not by random frame, to avoid leakage between near-identical frames.
- Smooth predictions over a sliding window before fusion.
- Known risk: the payload hangs between the drones, so it may sit at the edge of the (likely downward, fisheye) camera's view, or out of it entirely.

### 3. Fusion and decision
- Combine both signals into one belief P(attached), updated over time with a simple Bayes/HMM filter.
- Asymmetric thresholds, because a false "attached" costs more than an extra retry.
- Mission state machine addition:

```
APPROACH → HOOK → CLIMB_CLEAR → VERIFY (hover ~2–3 s, gather evidence)
   ├─ P(attached) > 0.6  → TRANSIT to drop-off
   ├─ P(attached) < 0.2  → RETRY (back off, re-approach), max N times → ABORT/land
   └─ otherwise          → keep holding/observing (optionally a small climb to make the weight change clearer)
```

- Thresholds (0.6 / 0.2), the hover time and N are placeholders to tune from data.

## Step 0: Feasibility test (do before building)
Hover the tethered pair with and without the payload. Log telemetry and save camera frames in both runs.
- Telemetry is viable if the hover-throttle gap (voltage-normalized) is clearly larger than run-to-run noise.
- Vision is viable if the payload or hook is actually visible in the frames.