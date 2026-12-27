
import numpy as np
import pandas as pd
import requests, zipfile, io
import torch
import torch.nn as nn
import torch.optim as optim
from torch.utils.data import DataLoader, TensorDataset

P_BASE = 200.0   

# ── 1. Download ──────────────────────────────────────────────────────
print("1. Downloading UCI household power dataset (~20 MB)...")
url = "https://archive.ics.uci.edu/static/public/235/individual+household+electric+power+consumption.zip"
r = requests.get(url, timeout=60)
r.raise_for_status()
z = zipfile.ZipFile(io.BytesIO(r.content))

with z.open('household_power_consumption.txt') as f:
    df = pd.read_csv(f, sep=';', na_values=['?'], dtype={'Date': str, 'Time': str}, low_memory=False)


print("2. Parsing timestamps and resampling to 30-minute slots...")
df = df.dropna(subset=['Date', 'Time', 'Global_active_power']).copy()
df['datetime'] = pd.to_datetime(df['Date'] + ' ' + df['Time'], format='%d/%m/%Y %H:%M:%S')
df.set_index('datetime', inplace=True)
df['Global_active_power'] = pd.to_numeric(df['Global_active_power'])

df_30m = df['Global_active_power'].resample('30min').mean().interpolate(method='time')
scale_factor = 180.0 / df_30m.quantile(0.98)   # map the household's typical peak to 180 W
power = (df_30m * scale_factor).values

times = df_30m.index
slots = (times.hour * 2 + times.minute // 30).values
weekends = (times.weekday >= 5).astype(np.float32)
print(f"   {len(power)} half-hour points, scaled peak {power.max():.1f} W, "
      f"span {times[0].date()} to {times[-1].date()}")

# ── 3. Build features: [sin(t), cos(t), weekend, L(t-1), L(t-48)] ────
print("3. Building features (one-step-ahead targets)...")
X_list, Y_list = [], []
for t in range(48, len(power)):
    theta = 2.0 * np.pi * slots[t] / 48.0
    X_list.append([np.sin(theta), np.cos(theta), weekends[t],
                    power[t - 1] / P_BASE, power[t - 48] / P_BASE])
    Y_list.append(power[t] / P_BASE)

X = np.array(X_list, dtype=np.float32)
Y = np.array(Y_list, dtype=np.float32).reshape(-1, 1)


split = int(0.80 * len(X))
X_train, X_test = torch.tensor(X[:split]), torch.tensor(X[split:])
Y_train, Y_test = torch.tensor(Y[:split]), torch.tensor(Y[split:])
power_test = power[48 + split:]
slots_test = slots[48 + split:]
weekends_test = weekends[48 + split:]
print(f"   train: {len(X_train)} points  |  held-out test: {len(X_test)} points")

# ── 4. Define and train the network (5 -> 16 -> 16 -> 1, matches forecaster.h) ──
class EdgeMLP(nn.Module):
    def __init__(self):
        super().__init__()
        self.fc1 = nn.Linear(5, 16)
        self.fc2 = nn.Linear(16, 16)
        self.fc3 = nn.Linear(16, 1)
        self.relu = nn.ReLU()
    def forward(self, x):
        return self.relu(self.fc3(self.relu(self.fc2(self.relu(self.fc1(x))))))
       

model = EdgeMLP()
optimizer = optim.Adam(model.parameters(), lr=0.003)
criterion = nn.L1Loss()   

train_loader = DataLoader(TensorDataset(X_train, Y_train), batch_size=128, shuffle=True)

print("4. Training (15 epochs)...")
for epoch in range(15):
    model.train()
    total = 0.0
    for bx, by in train_loader:
        optimizer.zero_grad()
        loss = criterion(model(bx), by)
        loss.backward()
        optimizer.step()
        total += loss.item() * len(bx)
    if (epoch + 1) % 5 == 0:
        print(f"   epoch {epoch+1}/15  train MAE (normalized) {total/len(X_train):.4f}")

# ── 5. Evaluate TWO ways ─────────────────────────────────────────────
model.eval()

# 5a. One-step-ahead MAE on held-out data (the standard, textbook number)
with torch.no_grad():
    y_pred = model(X_test).numpy().flatten() * P_BASE
    y_true = Y_test.numpy().flatten() * P_BASE
mae_onestep_nn = float(np.mean(np.abs(y_pred - y_true)))
mae_onestep_persist = float(np.mean(np.abs(X_test[:, 4].numpy() * P_BASE - y_true)))  # "same time yesterday"

# 5b. Chained 48-step rollout MAE - this is what the ESP32 ACTUALLY reports

def chained_day_mae(blend):
    weekday_base = np.zeros(48)
    for s in range(48):
        weekday_base[s] = power_test[slots_test == s].mean() if (slots_test == s).any() else 60.0
    errs = []
    day_starts = np.where(slots_test == 0)[0]
    for start in day_starts:
        if start + 48 > len(power_test):
            break
        run = power_test[start - 1] / P_BASE if start > 0 else 60.0 / P_BASE
        wknd = weekends_test[start]
        for i in range(48):
            theta = 2 * np.pi * i / 48.0
            with torch.no_grad():
                x = torch.tensor([[np.sin(theta), np.cos(theta), wknd, run,
                                    power_test[start + i - 48] / P_BASE if start + i >= 48 else run]],
                                  dtype=torch.float32)
                pred = model(x).item() * P_BASE
            pred = np.clip(pred, 0.0, 400.0)
            final = blend * pred + (1 - blend) * weekday_base[i]
            run = final / P_BASE
            errs.append(abs(final - power_test[start + i]))
    return float(np.mean(errs)) if errs else float('nan')

mae_chained_nn = chained_day_mae(0.5)
mae_chained_baseline = chained_day_mae(0.0)   # NN_BLEND=0

print("\n" + "=" * 60)
print("RESULTS")
print("-" * 60)
print(f"One-step-ahead MAE  - trained network:        {mae_onestep_nn:6.2f} W")
print(f"One-step-ahead MAE  - same-time-yesterday:     {mae_onestep_persist:6.2f} W")
print(f"Chained day-ahead MAE - NN_BLEND=0.5 (network): {mae_chained_nn:6.2f} W   <- matches the dashboard's MAE badge if you set NN_BLEND=0.5")
print(f"Chained day-ahead MAE - NN_BLEND=0.0 (baseline):{mae_chained_baseline:6.2f} W   <- matches the dashboard's MAE badge with the default NN_BLEND=0.0")
if mae_chained_nn < mae_chained_baseline:
    print(f"-> The trained network beats the slot-average baseline by "
          f"{(mae_chained_baseline-mae_chained_nn)/mae_chained_baseline*100:.1f}% on the dashboard's actual metric.")
else:
    print("-> On THIS metric the plain slot-average baseline is doing as well or better than the network.")
    print("   That is a legitimate, reportable result - it means you should leave NN_BLEND at 0.0")
    print("   and report the slot-average MAE as your system's accuracy instead of the network's.")
print("=" * 60)

# ── 6. Export weights in the exact format forecaster.h expects ───────
def to_c_matrix(name, tensor):
    arr = tensor.detach().numpy()
    if arr.ndim == 2:
        rows = ["  {" + ", ".join(f"{v:.4f}f" for v in row) + "}" for row in arr]
        return f"static const float {name}[{arr.shape[0]}][{arr.shape[1]}] = {{\n" + ",\n".join(rows) + "\n};"
    vals = ", ".join(f"{v:.4f}f" for v in arr)
    return f"static const float {name}[{arr.shape[0]}] = {{{vals}}};"

print("\n// ===== COPY EVERYTHING BELOW THIS LINE INTO forecaster.h ===== //")
print(to_c_matrix("W1", model.fc1.weight))
print(to_c_matrix("B1", model.fc1.bias))
print(to_c_matrix("W2", model.fc2.weight))
print(to_c_matrix("B2", model.fc2.bias))
print(to_c_matrix("W3", model.fc3.weight.flatten()))
print(f"static const float B3 = {model.fc3.bias.item():.4f}f;")
print("// ===== COPY EVERYTHING ABOVE THIS LINE INTO forecaster.h ===== //")
