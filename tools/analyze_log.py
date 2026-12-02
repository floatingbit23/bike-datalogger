#!/usr/bin/env python3
"""
Motorcycle Lean & Telemetry Data Logger — Post-Ride CSV Analyzer & Filter Tuner
===============================================================================

Reads 100 Hz telemetry `.csv` files recorded onto the microSD card by the ESP32
(`/logs/ride_YYYYMMDD_0001.csv`), prints a comprehensive ride summary, plots a
synchronized 4-panel telemetry dashboard (Lean Angle, Speed, G-Forces, and GPS
track colored by lean angle), and optionally re-simulates the 5-step dynamic
complementary filter offline so you can tune `alpha`, `lpf`, and `v_min` on
real canyon rides without going back out on the road.

Usage examples:
  python tools/analyze_log.py ride_20261202_0001.csv
  python tools/analyze_log.py ride_20261202_0001.csv --recompute --alpha 0.985 --lpf 0.45
  python tools/analyze_log.py --demo --save demo_telemetry.png
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Optional

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

GRAVITY_MSS = 9.80665
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi


def haversine_distance_km(lat: np.ndarray, lon: np.ndarray) -> float:
    """Compute cumulative ride distance (km) from valid GPS lat/lon arrays."""
    valid = (np.abs(lat) > 0.001) | (np.abs(lon) > 0.001)
    if np.count_nonzero(valid) < 2:
        return 0.0

    lat_r = np.radians(lat[valid])
    lon_r = np.radians(lon[valid])
    dlat = np.diff(lat_r)
    dlon = np.diff(lon_r)

    a = np.sin(dlat / 2.0) ** 2 + np.cos(lat_r[:-1]) * np.cos(lat_r[1:]) * np.sin(dlon / 2.0) ** 2
    c = 2.0 * np.arctan2(np.sqrt(a), np.sqrt(np.clip(1.0 - a, 0.0, 1.0)))
    step_km = 6371.0 * c
    # Ignore occasional impossible GPS jump > 200 m in a single 10 ms step
    return float(np.sum(step_km[step_km < 0.2]))


def recompute_lean_angle(
    df: pd.DataFrame,
    alpha_kin: float = 0.980,
    alpha_static: float = 0.985,
    alpha_disturbed: float = 0.995,
    lpf_alpha: Optional[float] = None,
    v_min_ms: float = 4.2,
    roll_offset_deg: float = 0.0,
) -> np.ndarray:
    """
    Offline Python replica of the ESP32 `LeanEstimator` 5-step complementary filter.

    Allows tuning `alpha_kin`, optional extra LPF smoothing (`lpf_alpha`), speed
    threshold (`v_min_ms`), and mounting roll offset (`roll_offset_deg`) directly
    against real recorded IMU + GPS data.
    """
    t_s = (df["timestamp_ms"].to_numpy(dtype=float) - df["timestamp_ms"].iloc[0]) * 1e-3
    dt_arr = np.diff(t_s, prepend=t_s[0] - 0.01)
    dt_arr = np.where((dt_arr <= 0.0) | (dt_arr > 0.25), 0.01, dt_arr)

    ax = df["ax"].to_numpy(dtype=float).copy()
    ay = df["ay"].to_numpy(dtype=float).copy()
    az = df["az"].to_numpy(dtype=float).copy()
    gx = df["gx"].to_numpy(dtype=float).copy()
    gy = df["gy"].to_numpy(dtype=float).copy()
    gz = df["gz"].to_numpy(dtype=float).copy()
    speed_ms = df["speed_kmh"].to_numpy(dtype=float) / 3.6
    sats = df["sats"].to_numpy(dtype=float)

    # Optional additional exponential LPF pass to test stronger vibration smoothing
    if lpf_alpha is not None and 0.0 < lpf_alpha < 1.0:
        for arr in (ax, ay, az, gx, gy, gz):
            for i in range(1, len(arr)):
                arr[i] = lpf_alpha * arr[i] + (1.0 - lpf_alpha) * arr[i - 1]

    n = len(df)
    lean_out = np.zeros(n, dtype=float)
    lean = math.degrees(math.atan2(ay[0], az[0])) - roll_offset_deg

    for i in range(n):
        dt = dt_arr[i]
        theta_acc = math.degrees(math.atan2(ay[i], az[i])) - roll_offset_deg

        # Step 3: 3D gyroscope yaw projection onto Earth vertical axis
        phi_sensor_rad = (lean + roll_offset_deg) * DEG_TO_RAD
        yaw_earth_rads = (
            (gy[i] * DEG_TO_RAD) * math.sin(phi_sensor_rad)
            + (gz[i] * DEG_TO_RAD) * math.cos(phi_sensor_rad)
        )
        theta_kin = math.degrees(math.atan2(speed_ms[i] * yaw_earth_rads, GRAVITY_MSS))

        # Step 5: Fast gyro integration + dynamic alpha selection
        gyro_pred = lean + gx[i] * dt
        abs_long_g = abs(ax[i])
        acc_norm = math.sqrt(ax[i] ** 2 + ay[i] ** 2 + az[i] ** 2)
        gps_moving = (sats[i] >= 4) and (speed_ms[i] > v_min_ms)

        if gps_moving:
            theta_ref = theta_kin
            disturbed = (abs_long_g > 0.35) or (acc_norm < 0.75)
            alpha = alpha_disturbed if disturbed else alpha_kin
        else:
            theta_ref = theta_acc
            disturbed = (abs_long_g > 0.35) or (acc_norm < 0.75) or (acc_norm > 1.35)
            alpha = alpha_disturbed if disturbed else alpha_static

        lean = max(-80.0, min(80.0, alpha * gyro_pred + (1.0 - alpha) * theta_ref))
        lean_out[i] = lean

    return lean_out


def generate_demo_dataframe(duration_s: float = 40.0, hz: int = 100) -> pd.DataFrame:
    """Create a physically consistent synthetic 100 Hz canyon ride DataFrame."""
    n = int(duration_s * hz)
    t = np.arange(n) / float(hz)
    dt = 1.0 / float(hz)

    lean_true = 35.0 * np.sin(0.32 * t) + 10.0 * np.sin(0.64 * t)
    gx_true = np.gradient(lean_true, dt)

    speed_ms = 23.0 + 7.0 * np.cos(0.32 * t)
    long_accel_g = np.gradient(speed_ms, dt) / GRAVITY_MSS

    phi_rad = np.radians(lean_true)
    yaw_earth_rads = (GRAVITY_MSS * np.tan(phi_rad)) / np.maximum(speed_ms, 1.0)
    yaw_earth_dps = np.degrees(yaw_earth_rads)

    rng = np.random.default_rng(42)
    gy = yaw_earth_dps * np.sin(phi_rad) + rng.normal(0.0, 0.35, n)
    gz = yaw_earth_dps * np.cos(phi_rad) + rng.normal(0.0, 0.35, n)
    gx = gx_true + rng.normal(0.0, 0.45, n)

    ax = long_accel_g + rng.normal(0.0, 0.03, n)
    ay = rng.normal(0.0, 0.03, n)  # Coordinated lean -> ay ~ 0 g
    az = (1.0 / np.cos(phi_rad)) + rng.normal(0.0, 0.03, n)

    # Integrate realistic GPS coordinates around Sierra de Guadarrama (Madrid)
    heading = np.cumsum(yaw_earth_rads * dt)
    lat = np.zeros(n)
    lon = np.zeros(n)
    lat[0] = 40.5567
    lon[0] = -4.1654
    for i in range(1, n):
        dn = speed_ms[i] * math.cos(heading[i]) * dt
        de = speed_ms[i] * math.sin(heading[i]) * dt
        lat[i] = lat[i - 1] + (dn / 111320.0)
        lon[i] = lon[i - 1] + (de / (111320.0 * math.cos(math.radians(lat[i - 1]))))

    cet_times = [
        f"11:{30 + int(sec // 60):02d}:{int(sec % 60):02d}.{int((sec % 1) * 100):02d}"
        for sec in t
    ]

    return pd.DataFrame({
        "timestamp_ms": (t * 1000.0).astype(int),
        "cet_time": cet_times,
        "lat": lat,
        "lon": lon,
        "speed_kmh": speed_ms * 3.6,
        "sats": np.full(n, 11, dtype=int),
        "ax": ax,
        "ay": ay,
        "az": az,
        "gx": gx,
        "gy": gy,
        "gz": gz,
        "lean_deg": lean_true,
        "brake_g": -ax,
        "lat_g": (speed_ms * yaw_earth_rads) / GRAVITY_MSS,
    })


def print_summary(df: pd.DataFrame, source_label: str) -> None:
    """Print clean session telemetry statistics to stdout."""
    t_s = (df["timestamp_ms"].to_numpy(dtype=float) - df["timestamp_ms"].iloc[0]) * 1e-3
    duration_s = float(t_s[-1]) if len(t_s) > 1 else 0.0
    avg_hz = (len(df) / duration_s) if duration_s > 0 else 0.0

    lean = df["lean_deg"].to_numpy(dtype=float)
    peak_left = float(np.abs(np.min(np.minimum(lean, 0.0))))
    peak_right = float(np.max(np.maximum(lean, 0.0)))

    speed = df["speed_kmh"].to_numpy(dtype=float)
    brake = df["brake_g"].to_numpy(dtype=float)
    lat_g = df["lat_g"].to_numpy(dtype=float)
    dist_km = haversine_distance_km(df["lat"].to_numpy(dtype=float), df["lon"].to_numpy(dtype=float))

    print("\n" + "=" * 62)
    print(f"  MotoLogger Ride Telemetry Summary — {source_label}")
    print("=" * 62)
    print(f"  Samples          : {len(df):,} rows ({avg_hz:.1f} Hz avg)")
    print(f"  Duration         : {int(duration_s // 60):02d}m {duration_s % 60:05.2f}s")
    print(f"  GPS Distance     : {dist_km:.2f} km")
    print(f"  Max / Avg Speed  : {np.max(speed):.1f} km/h  /  {np.mean(speed):.1f} km/h")
    print(f"  Max Lean LEFT    : {peak_left:.1f} deg")
    print(f"  Max Lean RIGHT   : {peak_right:.1f} deg")
    print(f"  Max Braking G    : {np.max(brake):.2f} G")
    print(f"  Max Accel G      : {abs(np.min(brake)):.2f} G")
    print(f"  Max Lateral G    : {np.max(np.abs(lat_g)):.2f} G")
    print(f"  Avg Satellites   : {np.mean(df['sats']):.1f}")
    print("=" * 62 + "\n")


def plot_telemetry(
    df: pd.DataFrame,
    title: str,
    recomputed_lean: Optional[np.ndarray] = None,
    save_path: Optional[Path] = None,
) -> None:
    """Render a dark high-contrast 4-panel telemetry dashboard."""
    t_s = (df["timestamp_ms"].to_numpy(dtype=float) - df["timestamp_ms"].iloc[0]) * 1e-3

    plt.style.use("dark_background")
    fig = plt.figure(figsize=(15, 9), facecolor="#0b1120")
    gs = fig.add_gridspec(3, 2, width_ratios=[2.0, 1.15], hspace=0.32, wspace=0.20)

    ax_lean = fig.add_subplot(gs[0, 0])
    ax_spd = fig.add_subplot(gs[1, 0], sharex=ax_lean)
    ax_g = fig.add_subplot(gs[2, 0], sharex=ax_lean)
    ax_map = fig.add_subplot(gs[:, 1])

    for ax in (ax_lean, ax_spd, ax_g, ax_map):
        ax.set_facecolor("#0f172a")
        ax.grid(True, color="#1e293b", linestyle="--", linewidth=0.7)

    # --- Panel 1: Lean Angle ---
    lean = df["lean_deg"].to_numpy(dtype=float)
    ax_lean.axhspan(-20, 20, color="#22c55e", alpha=0.06)
    ax_lean.axhspan(20, 35, color="#facc15", alpha=0.07)
    ax_lean.axhspan(-35, -20, color="#facc15", alpha=0.07)
    ax_lean.axhspan(35, 65, color="#ef4444", alpha=0.08)
    ax_lean.axhspan(-65, -35, color="#ef4444", alpha=0.08)
    ax_lean.axhline(0, color="#64748b", linewidth=1.0)

    ax_lean.plot(t_s, lean, color="#38bdf8", linewidth=1.6, label="Logged Lean (ESP32)")
    if recomputed_lean is not None:
        ax_lean.plot(
            t_s, recomputed_lean, color="#f97316", linewidth=1.3,
            linestyle="--", label="Recomputed Filter (Python)"
        )

    # Highlight left & right session peak points
    idx_r = int(np.argmax(lean))
    idx_l = int(np.argmin(lean))
    ax_lean.scatter([t_s[idx_r]], [lean[idx_r]], color="#ef4444", zorder=5, s=36)
    ax_lean.annotate(
        f"Max R: {lean[idx_r]:.1f}°",
        xy=(t_s[idx_r], lean[idx_r]), xytext=(6, 6),
        textcoords="offset points", color="#fca5a5", fontsize=9, fontweight="bold"
    )
    ax_lean.scatter([t_s[idx_l]], [lean[idx_l]], color="#ef4444", zorder=5, s=36)
    ax_lean.annotate(
        f"Max L: {abs(lean[idx_l]):.1f}°",
        xy=(t_s[idx_l], lean[idx_l]), xytext=(6, -14),
        textcoords="offset points", color="#fca5a5", fontsize=9, fontweight="bold"
    )

    ax_lean.set_title(f"Lean Angle (-Left / +Right) — {title}", fontsize=11, fontweight="bold")
    ax_lean.set_ylabel("Degrees (°)")
    ax_lean.legend(loc="upper right", fontsize=8)

    # --- Panel 2: GPS Speed ---
    ax_spd.plot(t_s, df["speed_kmh"], color="#22c55e", linewidth=1.6, label="GPS Speed")
    ax_spd.axhline(15.1, color="#facc15", linestyle=":", linewidth=1.0, label="Kinematic Threshold (15 km/h)")
    ax_spd.set_title("GPS Speed (10 Hz UBX-NAV-PVT)", fontsize=11, fontweight="bold")
    ax_spd.set_ylabel("km/h")
    ax_spd.legend(loc="upper right", fontsize=8)

    # --- Panel 3: Braking / Acceleration & Lateral G ---
    ax_g.axhline(0, color="#64748b", linewidth=0.9)
    ax_g.plot(t_s, df["brake_g"], color="#ef4444", linewidth=1.3, label="Brake (+G) / Accel (-G)")
    ax_g.plot(t_s, df["lat_g"], color="#a855f7", linewidth=1.2, alpha=0.85, label="Lateral Cornering G")
    ax_g.set_title("Longitudinal & Lateral G-Forces", fontsize=11, fontweight="bold")
    ax_g.set_ylabel("G")
    ax_g.set_xlabel("Ride Time (seconds)")
    ax_g.legend(loc="upper right", fontsize=8)

    # --- Panel 4: GPS Track Map Colored by |Lean Angle| ---
    lat = df["lat"].to_numpy(dtype=float)
    lon = df["lon"].to_numpy(dtype=float)
    valid_gps = (np.abs(lat) > 0.001) | (np.abs(lon) > 0.001)

    if np.count_nonzero(valid_gps) >= 2:
        sc = ax_map.scatter(
            lon[valid_gps],
            lat[valid_gps],
            c=np.abs(lean[valid_gps]),
            cmap="RdYlGn_r",
            vmin=0.0,
            vmax=45.0,
            s=10,
            linewidths=0,
        )
        ax_map.scatter([lon[valid_gps][0]], [lat[valid_gps][0]], color="#38bdf8", s=65, marker="o", label="Start")
        ax_map.scatter([lon[valid_gps][-1]], [lat[valid_gps][-1]], color="#f8fafc", s=75, marker="X", label="Finish")
        mean_lat = float(np.mean(lat[valid_gps]))
        ax_map.set_aspect(1.0 / max(math.cos(math.radians(mean_lat)), 0.1))
        cbar = fig.colorbar(sc, ax=ax_map, orientation="horizontal", pad=0.08, fraction=0.045)
        cbar.set_label("|Lean Angle| (°)")
        ax_map.legend(loc="upper right", fontsize=8)
    else:
        ax_map.text(0.5, 0.5, "No valid GPS track in CSV", ha="center", va="center", color="#94a3b8")

    ax_map.set_title("GPS Track Colored by Lean Angle", fontsize=11, fontweight="bold")
    ax_map.set_xlabel("Longitude (°)")
    ax_map.set_ylabel("Latitude (°)")

    fig.suptitle("MotoLogger — Motorcycle Telemetry Analysis", fontsize=14, fontweight="bold", y=0.98)

    if save_path is not None:
        fig.savefig(save_path, dpi=150, bbox_inches="tight", facecolor=fig.get_facecolor())
        print(f"Chart saved to: {save_path}")
        plt.close(fig)
    else:
        plt.show()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Analyze and tune Motorcycle Lean & Telemetry Data Logger CSV rides."
    )
    parser.add_argument("csv_file", nargs="?", type=Path, help="Path to microSD ride_*.csv file")
    parser.add_argument("--demo", action="store_true", help="Generate and plot a synthetic canyon ride")
    parser.add_argument("--recompute", action="store_true", help="Re-run the 5-step filter offline in Python")
    parser.add_argument("--alpha", type=float, default=0.980, help="Kinematic complementary alpha (default: 0.980)")
    parser.add_argument("--lpf", type=float, default=None, help="Optional extra software LPF alpha (0..1)")
    parser.add_argument("--v-min", type=float, default=4.2, help="Kinematic speed threshold in m/s (default: 4.2)")
    parser.add_argument("--roll-offset", type=float, default=0.0, help="Extra mounting zero offset in deg")
    parser.add_argument("--save", type=Path, default=None, help="Save plot image to PNG instead of opening window")
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.demo:
        df = generate_demo_dataframe()
        label = "Synthetic Canyon Demo (100 Hz)"
    elif args.csv_file is not None:
        if not args.csv_file.exists():
            raise SystemExit(f"Error: CSV file not found: {args.csv_file}")
        df = pd.read_csv(args.csv_file)
        label = args.csv_file.name
    else:
        raise SystemExit("Provide a CSV file path or pass --demo. Run with --help for options.")

    required_cols = {"timestamp_ms", "lat", "lon", "speed_kmh", "sats", "ax", "ay", "az", "gx", "gy", "gz", "lean_deg", "brake_g", "lat_g"}
    missing = required_cols - set(df.columns)
    if missing:
        raise SystemExit(f"Error: CSV is missing required columns: {sorted(missing)}")

    print_summary(df, label)

    recomputed = None
    if args.recompute:
        recomputed = recompute_lean_angle(
            df,
            alpha_kin=args.alpha,
            lpf_alpha=args.lpf,
            v_min_ms=args.v_min,
            roll_offset_deg=args.roll_offset,
        )
        diff = np.abs(recomputed - df["lean_deg"].to_numpy(dtype=float))
        print(f"[Tuner] Recomputed filter (alpha={args.alpha}, v_min={args.v_min} m/s) "
              f"-> mean |diff| = {np.mean(diff):.2f} deg, max |diff| = {np.max(diff):.2f} deg")

    plot_telemetry(df, label, recomputed_lean=recomputed, save_path=args.save)


if __name__ == "__main__":
    main()
