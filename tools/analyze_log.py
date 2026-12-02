#!/usr/bin/env python3
"""
Motorcycle Lean & Telemetry Data Logger — Post-Ride CSV Analyzer & Filter Tuner
===============================================================================

Reads 100 Hz telemetry `.csv` files recorded onto the microSD card by the ESP32
(`/logs/ride_YYYYMMDD_0001.csv`), prints a comprehensive ride summary, renders
an F1/MotoGP broadcast-style telemetry dashboard (KPI strip with distance &
duration, synchronized Lean Angle, Speed, Braking/Accel & Lateral G traces,
clean circuit-style GPS map colored by lean angle, and G-G Friction Circle),
and optionally re-simulates the 5-step dynamic complementary filter offline.

Usage examples:
  python tools/analyze_log.py logs/ride_20261202_0001_sample.csv
  python tools/analyze_log.py ride_20261202_0001.csv --recompute --alpha 0.985 --lpf 0.45
  python tools/analyze_log.py --demo --save demo_telemetry.png
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Optional

import matplotlib.gridspec as gridspec
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.ticker import FuncFormatter
import numpy as np
import pandas as pd

GRAVITY_MSS = 9.80665
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi

# F1 / MotoGP Broadcast Dark Carbon Palette
BG_DARK = "#090d16"
PANEL_BG = "#101726"
CARD_BG = "#141d2f"
BORDER_COL = "#24324a"
GRID_COL = "#1c273d"
TEXT_MAIN = "#f8fafc"
TEXT_MUTED = "#94a3b8"
F1_RED = "#e10600"
CYAN = "#38bdf8"
GREEN = "#22c55e"
YELLOW = "#facc15"
RED = "#ef4444"
PURPLE = "#c084fc"
ORANGE = "#fb923c"


def format_duration(seconds: float) -> str:
    """Format duration cleanly as HH:MM:SS (if >= 1 h) or MM:SS."""
    total_s = max(0, int(round(seconds)))
    h = total_s // 3600
    m = (total_s % 3600) // 60
    s = total_s % 60
    if h > 0:
        return f"{h:d}h {m:02d}m {s:02d}s"
    return f"{m:02d}m {s:02d}s"


def format_time_axis(x: float, _pos: int) -> str:
    """Format X-axis tick seconds as MM:SS or H:MM:SS for instant readability."""
    total_s = max(0, int(round(x)))
    h = total_s // 3600
    m = (total_s % 3600) // 60
    s = total_s % 60
    if h > 0:
        return f"{h}:{m:02d}:{s:02d}"
    return f"{m:02d}:{s:02d}"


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
    # Ignore occasional impossible GPS jump > 200 m in a single step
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

        phi_sensor_rad = (lean + roll_offset_deg) * DEG_TO_RAD
        yaw_earth_rads = (
            (gy[i] * DEG_TO_RAD) * math.sin(phi_sensor_rad)
            + (gz[i] * DEG_TO_RAD) * math.cos(phi_sensor_rad)
        )
        theta_kin = math.degrees(math.atan2(speed_ms[i] * yaw_earth_rads, GRAVITY_MSS))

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
    ay = rng.normal(0.0, 0.03, n)
    az = (1.0 / np.cos(phi_rad)) + rng.normal(0.0, 0.03, n)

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


def compute_ride_metrics(df: pd.DataFrame) -> dict:
    """Compute all key ride KPIs once for both terminal output and the graphic header."""
    t_s = (df["timestamp_ms"].to_numpy(dtype=float) - df["timestamp_ms"].iloc[0]) * 1e-3
    duration_s = float(t_s[-1]) if len(t_s) > 1 else 0.0
    avg_hz = (len(df) / duration_s) if duration_s > 0 else 0.0

    lean = df["lean_deg"].to_numpy(dtype=float)
    peak_left = float(np.abs(np.min(np.minimum(lean, 0.0))))
    peak_right = float(np.max(np.maximum(lean, 0.0)))

    speed = df["speed_kmh"].to_numpy(dtype=float)
    brake = df["brake_g"].to_numpy(dtype=float)
    lat_g = df["lat_g"].to_numpy(dtype=float)
    dist_km = haversine_distance_km(
        df["lat"].to_numpy(dtype=float),
        df["lon"].to_numpy(dtype=float),
    )

    cet_start = ""
    if "cet_time" in df.columns:
        valid_cet = df["cet_time"].dropna().astype(str)
        valid_cet = valid_cet[valid_cet.str.len() >= 5]
        if not valid_cet.empty:
            cet_start = valid_cet.iloc[0][:5] + " CET"

    return {
        "t_s": t_s,
        "samples": len(df),
        "avg_hz": avg_hz,
        "duration_s": duration_s,
        "duration_str": format_duration(duration_s),
        "dist_km": dist_km,
        "max_speed": float(np.max(speed)),
        "avg_speed": float(np.mean(speed)),
        "peak_left": peak_left,
        "peak_right": peak_right,
        "max_brake": float(np.max(brake)),
        "max_accel": float(abs(np.min(brake))),
        "max_lat_g": float(np.max(np.abs(lat_g))),
        "avg_sats": float(np.mean(df["sats"])),
        "cet_start": cet_start,
    }


def print_summary(metrics: dict, source_label: str) -> None:
    """Print clean session telemetry statistics to stdout."""
    print("\n" + "=" * 62)
    print(f"  MotoLogger Ride Telemetry Summary — {source_label}")
    print("=" * 62)
    print(f"  Samples          : {metrics['samples']:,} rows ({metrics['avg_hz']:.1f} Hz avg)")
    print(f"  Duration         : {metrics['duration_str']}")
    print(f"  GPS Distance     : {metrics['dist_km']:.2f} km")
    print(f"  Max / Avg Speed  : {metrics['max_speed']:.1f} km/h  /  {metrics['avg_speed']:.1f} km/h")
    print(f"  Max Lean LEFT    : {metrics['peak_left']:.1f} deg")
    print(f"  Max Lean RIGHT   : {metrics['peak_right']:.1f} deg")
    print(f"  Max Braking G    : {metrics['max_brake']:.2f} G")
    print(f"  Max Accel G      : {metrics['max_accel']:.2f} G")
    print(f"  Max Lateral G    : {metrics['max_lat_g']:.2f} G")
    print(f"  Avg Satellites   : {metrics['avg_sats']:.1f}")
    print("=" * 62 + "\n")


def _style_trace_axis(ax: plt.Axes) -> None:
    """Apply sleek F1 broadcast telemetry styling to a time-series subplot."""
    ax.set_facecolor(PANEL_BG)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color(BORDER_COL)
    ax.spines["bottom"].set_color(BORDER_COL)
    ax.tick_params(colors=TEXT_MUTED, labelsize=9)
    ax.grid(True, color=GRID_COL, linestyle="--", linewidth=0.75, alpha=0.9)


def _draw_kpi_header(fig: plt.Figure, ax_hdr: plt.Axes, title: str, m: dict) -> None:
    """Render an F1-style top title bar and 5 KPI telemetry summary cards."""
    ax_hdr.set_facecolor(BG_DARK)
    ax_hdr.set_xlim(0, 1)
    ax_hdr.set_ylim(0, 1)
    ax_hdr.axis("off")

    # Left F1 red accent stripe + title + ride metadata
    ax_hdr.add_patch(mpatches.FancyBboxPatch(
        (0.0, 0.62), 0.0045, 0.34,
        boxstyle="round,pad=0.001", facecolor=F1_RED, edgecolor="none"
    ))
    ax_hdr.text(
        0.012, 0.85, "MOTOLOGGER  //  TELEMETRY ANALYSIS",
        color=TEXT_MAIN, fontsize=15, fontweight="bold", va="center", ha="left"
    )
    meta_parts = [title, f"{m['avg_hz']:.0f} Hz", f"{m['avg_sats']:.0f} SAT avg"]
    if m["cet_start"]:
        meta_parts.insert(1, m["cet_start"])
    ax_hdr.text(
        0.012, 0.66, "   ·   ".join(meta_parts),
        color=TEXT_MUTED, fontsize=9.5, va="center", ha="left"
    )

    # 5 broadcast KPI cards across the bottom of the header
    cards = [
        ("DISTANCE", f"{m['dist_km']:.2f} km", "GPS Track", CYAN),
        ("DURATION", m["duration_str"], f"{m['samples']:,} samples", "#e2e8f0"),
        ("TOP / AVG SPEED", f"{m['max_speed']:.1f} km/h", f"Avg {m['avg_speed']:.1f} km/h", GREEN),
        ("MAX LEAN (L / R)", f"{m['peak_left']:.1f}°  |  {m['peak_right']:.1f}°", "Left  |  Right", YELLOW),
        ("PEAK BRAKE / LAT G", f"{m['max_brake']:.2f} G  |  {m['max_lat_g']:.2f} G", f"Max Accel {m['max_accel']:.2f} G", RED),
    ]

    n_cards = len(cards)
    gap = 0.012
    card_w = (1.0 - gap * (n_cards - 1)) / n_cards

    for idx, (label, main_val, sub_val, accent) in enumerate(cards):
        x0 = idx * (card_w + gap)
        # Card background
        ax_hdr.add_patch(mpatches.FancyBboxPatch(
            (x0, 0.02), card_w, 0.50,
            boxstyle="round,pad=0.004,rounding_size=0.012",
            facecolor=CARD_BG, edgecolor=BORDER_COL, linewidth=1.0
        ))
        # Colored top accent strip (signature F1 telemetry card detail)
        ax_hdr.add_patch(mpatches.Rectangle(
            (x0 + 0.004, 0.50), card_w - 0.008, 0.026,
            facecolor=accent, edgecolor="none"
        ))
        ax_hdr.text(
            x0 + 0.012, 0.41, label,
            color=TEXT_MUTED, fontsize=8, fontweight="bold", va="center", ha="left"
        )
        ax_hdr.text(
            x0 + 0.012, 0.24, main_val,
            color=TEXT_MAIN, fontsize=13, fontweight="bold", va="center", ha="left"
        )
        ax_hdr.text(
            x0 + 0.012, 0.09, sub_val,
            color=accent, fontsize=8.5, va="center", ha="left", alpha=0.9
        )


def plot_telemetry(
    df: pd.DataFrame,
    metrics: dict,
    title: str,
    recomputed_lean: Optional[np.ndarray] = None,
    save_path: Optional[Path] = None,
) -> None:
    """Render an F1/MotoGP broadcast-style telemetry dashboard."""
    t_s = metrics["t_s"]
    lean = df["lean_deg"].to_numpy(dtype=float)
    speed = df["speed_kmh"].to_numpy(dtype=float)
    brake = df["brake_g"].to_numpy(dtype=float)
    lat_g = df["lat_g"].to_numpy(dtype=float)

    plt.style.use("dark_background")
    plt.rcParams["font.family"] = "sans-serif"
    plt.rcParams["font.sans-serif"] = ["Segoe UI", "DejaVu Sans", "Arial"]

    fig = plt.figure(figsize=(16.5, 10.2), facecolor=BG_DARK)

    # Outer layout: Top KPI Banner (15%) + Main Telemetry Body (85%)
    outer = gridspec.GridSpec(2, 1, height_ratios=[0.16, 0.84], hspace=0.14,
                              left=0.055, right=0.975, top=0.97, bottom=0.055)

    ax_hdr = fig.add_subplot(outer[0])
    _draw_kpi_header(fig, ax_hdr, title, metrics)

    # Main Body: Left column (3 synchronized traces) | Right column (Track Map + G-G Circle)
    body = gridspec.GridSpecFromSubplotSpec(1, 2, subplot_spec=outer[1], width_ratios=[1.85, 1.0], wspace=0.14)
    left_gs = gridspec.GridSpecFromSubplotSpec(3, 1, subplot_spec=body[0], hspace=0.28)
    right_gs = gridspec.GridSpecFromSubplotSpec(2, 1, subplot_spec=body[1], height_ratios=[1.15, 1.0], hspace=0.24)

    ax_lean = fig.add_subplot(left_gs[0])
    ax_spd = fig.add_subplot(left_gs[1], sharex=ax_lean)
    ax_g = fig.add_subplot(left_gs[2], sharex=ax_lean)
    ax_map = fig.add_subplot(right_gs[0])
    ax_gg = fig.add_subplot(right_gs[1])

    for ax in (ax_lean, ax_spd, ax_g):
        _style_trace_axis(ax)

    # =========================================================================
    # PANEL 1 — LEAN ANGLE (-Left / +Right)
    # =========================================================================
    ax_lean.axhline(0, color="#64748b", linewidth=1.0, zorder=2)
    for thresh, col in ((20, YELLOW), (-20, YELLOW), (35, RED), (-35, RED)):
        ax_lean.axhline(thresh, color=col, linestyle=":", linewidth=0.9, alpha=0.55, zorder=1)

    # Soft telemetry area fill under lean curve
    ax_lean.fill_between(t_s, 0, lean, where=(lean >= 0), color=CYAN, alpha=0.14, interpolate=True)
    ax_lean.fill_between(t_s, 0, lean, where=(lean < 0), color=ORANGE, alpha=0.14, interpolate=True)
    ax_lean.plot(t_s, lean, color=CYAN, linewidth=1.9, label="Lean Angle (ESP32)", zorder=4)

    if recomputed_lean is not None:
        ax_lean.plot(
            t_s, recomputed_lean, color=ORANGE, linewidth=1.35,
            linestyle="--", label="Recomputed Filter (Python)", zorder=5
        )

    # Peak L/R callout pills with safe vertical headroom
    y_max_lean = max(55.0, max(metrics["peak_left"], metrics["peak_right"]) + 16.0)
    ax_lean.set_ylim(-y_max_lean, y_max_lean)

    idx_r = int(np.argmax(lean))
    idx_l = int(np.argmin(lean))
    if lean[idx_r] > 5.0:
        ax_lean.scatter([t_s[idx_r]], [lean[idx_r]], color=RED, edgecolors=TEXT_MAIN, linewidth=1.2, s=48, zorder=6)
        ax_lean.annotate(
            f"MAX R  {lean[idx_r]:.1f}°",
            xy=(t_s[idx_r], lean[idx_r]),
            xytext=(10, 6), textcoords="offset points",
            color=TEXT_MAIN, fontsize=8.5, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.25", facecolor="#7f1d1d", edgecolor=RED, lw=0.9),
        )
    if lean[idx_l] < -5.0:
        ax_lean.scatter([t_s[idx_l]], [lean[idx_l]], color=ORANGE, edgecolors=TEXT_MAIN, linewidth=1.2, s=48, zorder=6)
        ax_lean.annotate(
            f"MAX L  {abs(lean[idx_l]):.1f}°",
            xy=(t_s[idx_l], lean[idx_l]),
            xytext=(10, -14), textcoords="offset points",
            color=TEXT_MAIN, fontsize=8.5, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.25", facecolor="#7c2d12", edgecolor=ORANGE, lw=0.9),
        )

    ax_lean.set_title("LEAN ANGLE  (- Left  /  + Right)", loc="left", fontsize=10.5, fontweight="bold", color=TEXT_MAIN, pad=6)
    ax_lean.set_ylabel("Degrees (°)", color=TEXT_MUTED, fontsize=9)
    ax_lean.legend(loc="upper right", frameon=True, facecolor=CARD_BG, edgecolor=BORDER_COL, fontsize=8.5)

    # =========================================================================
    # PANEL 2 — GPS SPEED (km/h)
    # =========================================================================
    ax_spd.fill_between(t_s, 0, speed, color=GREEN, alpha=0.14)
    ax_spd.plot(t_s, speed, color=GREEN, linewidth=1.9, label="Speed (10 Hz GPS)")
    ax_spd.axhline(metrics["avg_speed"], color="#64748b", linestyle="--", linewidth=1.0,
                   label=f"Avg ({metrics['avg_speed']:.1f} km/h)")
    ax_spd.axhline(15.1, color=YELLOW, linestyle=":", linewidth=0.95, alpha=0.75,
                   label="Kinematic Mode (>15 km/h)")

    idx_v = int(np.argmax(speed))
    ax_spd.scatter([t_s[idx_v]], [speed[idx_v]], color=GREEN, edgecolors=TEXT_MAIN, linewidth=1.2, s=44, zorder=6)
    ax_spd.annotate(
        f"TOP  {speed[idx_v]:.1f} km/h",
        xy=(t_s[idx_v], speed[idx_v]),
        xytext=(10, 4), textcoords="offset points",
        color=TEXT_MAIN, fontsize=8.5, fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#14532d", edgecolor=GREEN, lw=0.9),
    )

    ax_spd.set_ylim(0, max(30.0, metrics["max_speed"] * 1.22))
    ax_spd.set_title("SPEED", loc="left", fontsize=10.5, fontweight="bold", color=TEXT_MAIN, pad=6)
    ax_spd.set_ylabel("km/h", color=TEXT_MUTED, fontsize=9)
    ax_spd.legend(loc="upper right", frameon=True, facecolor=CARD_BG, edgecolor=BORDER_COL, fontsize=8.5, ncol=3)

    # =========================================================================
    # PANEL 3 — BRAKING (+G), ACCELERATION (-G) & LATERAL CORNERING G
    # =========================================================================
    ax_g.axhline(0, color="#64748b", linewidth=1.0, zorder=2)
    ax_g.fill_between(t_s, 0, brake, where=(brake >= 0), color=RED, alpha=0.28, interpolate=True, label="Braking (+G)")
    ax_g.fill_between(t_s, 0, brake, where=(brake < 0), color=GREEN, alpha=0.24, interpolate=True, label="Acceleration (-G)")
    ax_g.plot(t_s, brake, color="#f87171", linewidth=1.1, alpha=0.85)
    ax_g.plot(t_s, lat_g, color=PURPLE, linewidth=1.8, label="Cornering Lateral G")

    g_lim = max(1.1, max(metrics["max_brake"], metrics["max_accel"], metrics["max_lat_g"]) * 1.25)
    ax_g.set_ylim(-g_lim, g_lim)
    ax_g.xaxis.set_major_formatter(FuncFormatter(format_time_axis))
    ax_g.set_title("BRAKING / ACCELERATION & CORNERING G-FORCES", loc="left", fontsize=10.5, fontweight="bold", color=TEXT_MAIN, pad=6)
    ax_g.set_ylabel("G-Force", color=TEXT_MUTED, fontsize=9)
    ax_g.set_xlabel("Ride Time (MM:SS)", color=TEXT_MUTED, fontsize=9.5, fontweight="bold")
    ax_g.legend(loc="upper right", frameon=True, facecolor=CARD_BG, edgecolor=BORDER_COL, fontsize=8.5, ncol=3)

    # =========================================================================
    # PANEL 4 (TOP-RIGHT) — F1 CIRCUIT-STYLE GPS ROUTE MAP COLORED BY |LEAN|
    # =========================================================================
    ax_map.set_facecolor(PANEL_BG)
    for spine in ax_map.spines.values():
        spine.set_color(BORDER_COL)
    ax_map.set_xticks([])
    ax_map.set_yticks([])

    lat = df["lat"].to_numpy(dtype=float)
    lon = df["lon"].to_numpy(dtype=float)
    valid_gps = (np.abs(lat) > 0.001) | (np.abs(lon) > 0.001)

    if np.count_nonzero(valid_gps) >= 2:
        # Project lat/lon to local meters (East X, North Y) so map aspect ratio is 1:1 true geometry
        lat_v = lat[valid_gps]
        lon_v = lon[valid_gps]
        lean_v = np.abs(lean[valid_gps])
        mean_lat_rad = math.radians(float(np.mean(lat_v)))
        x_m = (lon_v - lon_v[0]) * 111320.0 * math.cos(mean_lat_rad)
        y_m = (lat_v - lat_v[0]) * 111320.0

        # Downsample slightly if huge file (>10k points) for crisp rendering speed
        step = max(1, len(x_m) // 3000)
        xs, ys, ls = x_m[::step], y_m[::step], lean_v[::step]

        # Dark asphalt track casing underneath the colored telemetry ribbon
        ax_map.plot(xs, ys, color="#1e293b", linewidth=7.5, solid_capstyle="round", zorder=2)

        points = np.array([xs, ys]).T.reshape(-1, 1, 2)
        segments = np.concatenate([points[:-1], points[1:]], axis=1)
        lc = LineCollection(segments, cmap="RdYlGn_r", norm=plt.Normalize(0.0, 45.0), linewidth=4.2, zorder=3)
        lc.set_array(ls[:-1])
        ax_map.add_collection(lc)

        # Start & Finish circuit markers
        ax_map.scatter([xs[0]], [ys[0]], color=CYAN, edgecolors=BG_DARK, linewidth=1.8, s=90, zorder=5, label="Start")
        ax_map.scatter([xs[-1]], [ys[-1]], color=TEXT_MAIN, edgecolors=BG_DARK, linewidth=1.5, s=95, marker="X", zorder=5, label="Finish")

        ax_map.set_aspect("equal", adjustable="datalim")
        ax_map.margins(x=0.14, y=0.18)
        ax_map.autoscale_view()

        # Distance & duration badge inside map corner
        ax_map.text(
            0.03, 0.95, f"{metrics['dist_km']:.2f} km  ·  {metrics['duration_str']}",
            transform=ax_map.transAxes, color=TEXT_MAIN, fontsize=9, fontweight="bold",
            va="top", ha="left",
            bbox=dict(boxstyle="round,pad=0.3", facecolor=CARD_BG, edgecolor=BORDER_COL, alpha=0.92),
        )
        ax_map.legend(loc="lower right", frameon=True, facecolor=CARD_BG, edgecolor=BORDER_COL, fontsize=8.5)

        cbar = fig.colorbar(lc, ax=ax_map, orientation="horizontal", pad=0.04, fraction=0.055)
        cbar.set_label("|Lean Angle| (°)", color=TEXT_MUTED, fontsize=8.5)
        cbar.ax.tick_params(colors=TEXT_MUTED, labelsize=8)
        cbar.outline.set_edgecolor(BORDER_COL)
    else:
        ax_map.text(0.5, 0.5, "No valid GPS track in CSV", ha="center", va="center", color=TEXT_MUTED)

    ax_map.set_title("GPS ROUTE MAP  (Colored by Lean Angle)", loc="left", fontsize=10.5, fontweight="bold", color=TEXT_MAIN, pad=6)

    # =========================================================================
    # PANEL 5 (BOTTOM-RIGHT) — F1 FRICTION CIRCLE (G-G DIAGRAM)
    # =========================================================================
    ax_gg.set_facecolor(PANEL_BG)
    for spine in ax_gg.spines.values():
        spine.set_color(BORDER_COL)

    gg_max = max(1.22, max(metrics["max_brake"], metrics["max_accel"], metrics["max_lat_g"]) * 1.24)
    # Concentric 0.5 G and 1.0 G reference rings
    for r_g in (0.5, 1.0):
        if r_g <= gg_max:
            ring = plt.Circle((0, 0), r_g, fill=False, edgecolor="#334155", linestyle="--", linewidth=0.9, zorder=1)
            ax_gg.add_patch(ring)
            ax_gg.text(r_g * 0.72, -r_g * 0.72, f"{r_g:.1f}G", color="#64748b", fontsize=7.5, ha="center", va="center")

    ax_gg.axhline(0, color="#334155", linewidth=0.9, zorder=1)
    ax_gg.axvline(0, color="#334155", linewidth=0.9, zorder=1)

    step_gg = max(1, len(lat_g) // 2500)
    sc_gg = ax_gg.scatter(
        lat_g[::step_gg], brake[::step_gg],
        c=np.abs(lean[::step_gg]), cmap="RdYlGn_r", vmin=0.0, vmax=45.0,
        s=10, alpha=0.65, linewidths=0, zorder=3
    )

    ax_gg.set_xlim(-gg_max, gg_max)
    ax_gg.set_ylim(-gg_max, gg_max)
    ax_gg.set_aspect("equal", adjustable="box")
    ax_gg.tick_params(colors=TEXT_MUTED, labelsize=8.5)

    # Clear user-friendly quadrant labels
    ax_gg.text(0, gg_max * 0.93, "BRAKING", color="#fca5a5", fontsize=8, fontweight="bold", ha="center", va="top")
    ax_gg.text(0, -gg_max * 0.93, "ACCEL", color="#86efac", fontsize=8, fontweight="bold", ha="center", va="bottom")
    ax_gg.text(-gg_max * 0.95, gg_max * 0.12, "LEFT", color=TEXT_MUTED, fontsize=8, fontweight="bold", ha="left", va="bottom")
    ax_gg.text(gg_max * 0.95, gg_max * 0.12, "RIGHT", color=TEXT_MUTED, fontsize=8, fontweight="bold", ha="right", va="bottom")

    ax_gg.set_title("G-G FRICTION CIRCLE  (Grip Usage)", loc="left", fontsize=10.5, fontweight="bold", color=TEXT_MAIN, pad=6)
    ax_gg.set_xlabel("Lateral Cornering G", color=TEXT_MUTED, fontsize=8.5)
    ax_gg.set_ylabel("Brake (+) / Accel (-) G", color=TEXT_MUTED, fontsize=8.5)

    if save_path is not None:
        fig.savefig(save_path, dpi=160, facecolor=BG_DARK)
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
        label = "Synthetic Canyon Demo"
    elif args.csv_file is not None:
        if not args.csv_file.exists():
            raise SystemExit(f"Error: CSV file not found: {args.csv_file}")
        df = pd.read_csv(args.csv_file)
        label = args.csv_file.name
    else:
        raise SystemExit("Provide a CSV file path or pass --demo. Run with --help for options.")

    required_cols = {
        "timestamp_ms", "lat", "lon", "speed_kmh", "sats",
        "ax", "ay", "az", "gx", "gy", "gz", "lean_deg", "brake_g", "lat_g"
    }
    missing = required_cols - set(df.columns)
    if missing:
        raise SystemExit(f"Error: CSV is missing required columns: {sorted(missing)}")

    metrics = compute_ride_metrics(df)
    print_summary(metrics, label)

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

    plot_telemetry(df, metrics, label, recomputed_lean=recomputed, save_path=args.save)


if __name__ == "__main__":
    main()
