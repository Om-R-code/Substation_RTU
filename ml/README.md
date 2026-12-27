# Load Forecaster Training (`train_forecaster.py`)

This script trains the `5 → 16 → 16 → 1` PyTorch MLP (`EdgeMLP`) used by `firmware/SmartSubstation_v2_forecast/forecaster.h` to generate day-ahead load forecasts on the ESP32.

## Dataset
* **Source:** UCI *Individual household electric power consumption* dataset (~20 MB, downloaded automatically inside the script).
* **Preprocessing:** Resampled to **30-minute slots** (48 slots/day) and scaled so the 98th percentile peak maps to **180 W** to match the RTU prototype.
* **Features:** `[sin(θ), cos(θ), is_weekend, L(t-1), L(t-48)]`, normalized by `P_BASE = 200.0` (matches `P_BASE_NORM` in `forecaster.h`).
* **Split:** Chronological **80% train / 20% held-out test** split to avoid data leakage.

## How to Run (Google Colab)
1. Open [Google Colab](https://colab.research.google.com/) and create a new notebook.
2. Paste `train_forecaster.py` into a single cell and press **Shift + Enter** (takes ~2–4 minutes).
3. At the bottom of the output, copy the **RESULTS** error metrics (in watts) and the generated C++ weight block (`W1`, `B1`, `W2`, `B2`, `W3`, `B3`).
4. Paste the C++ arrays into `forecaster.h`, replacing the placeholder weights.
5. Set `#define NN_BLEND 0.5f` in `forecaster.h` **only if** the trained network beats the slot-average baseline on the chained 48-step day-ahead MAE metric; otherwise leave `NN_BLEND` at `0.0f`.

## Evaluation Metrics
The script reports two metrics on the held-out test set:
* **One-step-ahead MAE:** Standard single-slot prediction error vs. same-time-yesterday persistence.
* **Chained 48-step day-ahead MAE:** Mirrors the ESP32 dashboard metric by feeding each predicted slot into the next over a full 24-hour rollout.

| Metric | Error (W) |
| :--- | :--- |
| One-step-ahead MAE (Trained Network) | *Fill from Colab output* |
| One-step-ahead MAE (Same-time-yesterday) | *Fill from Colab output* |
| Chained day-ahead MAE (`NN_BLEND = 0.5`) | *Fill from Colab output* |
| Chained day-ahead MAE (`NN_BLEND = 0.0` baseline) | *Fill from Colab output* |
```[cite: 4]

Make sure to rename `train_forecaster-1.py` to `train_forecaster.py` inside `ml_training/` so it matches the README[cite: 4].