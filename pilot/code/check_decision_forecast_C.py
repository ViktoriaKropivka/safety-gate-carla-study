import csv
from pathlib import Path

forecast_file = Path("gate_c_6m_decision_forecast.csv")
actual_file = Path("gate_c_6m_zero_delay.csv")

def read_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))

forecast = read_csv(forecast_file)
actual = read_csv(actual_file)

origin = float(forecast[0]["forecast_origin_episode_time_s"])
pred = {
    round(origin + float(r["tau_s"]), 6): float(r["predicted_gap_m"])
    for r in forecast
    if r.get("tau_s") and r.get("predicted_gap_m")
}

time_col = "episode_time_s"
gap_col = "bumper_gap_m"

matched = []
skipped = 0

for r in actual:
    time_value = r.get(time_col, "").strip()
    gap_value = r.get(gap_col, "").strip()

    if not time_value or not gap_value:
        skipped += 1
        continue

    try:
        t = round(float(time_value), 6)
        measured = float(gap_value)
    except ValueError:
        skipped += 1
        continue

    if t in pred:
        matched.append((t, pred[t], measured, abs(pred[t] - measured)))

if not matched:
    raise SystemExit("Нет совпадающих временных точек.")

matched.sort(key=lambda x: x[0])

max_row = max(matched, key=lambda x: x[3])
pred_min_row = min(matched, key=lambda x: x[1])
actual_min_row = min(matched, key=lambda x: x[2])

print("\n--- DECISION-FORECAST VALIDATION: C ---")
print(f"Forecast origin: {origin:.5f} s")
print(f"Matched window: {matched[0][0]:.5f} - {matched[-1][0]:.5f} s")
print(f"Matched points: {len(matched)}")
print(f"Skipped actual rows: {skipped}")
print(f"Max trajectory error: {max_row[3]:.6f} m")
print(f"At time: {max_row[0]:.5f} s")
print(f"Predicted gap there: {max_row[1]:.6f} m")
print(f"Actual gap there: {max_row[2]:.6f} m")
print(f"Predicted minimum gap: {pred_min_row[1]:.6f} m at {pred_min_row[0]:.5f} s")
print(f"Actual minimum gap: {actual_min_row[2]:.6f} m at {actual_min_row[0]:.5f} s")
print(f"Minimum-gap error: {abs(pred_min_row[1] - actual_min_row[2]):.6f} m")