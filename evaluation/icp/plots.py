"""Comparison plots of the offline ICP benchmark (matplotlib, lazy import, Agg backend).

Split out of evaluation/icp_benchmark.py (2026-12-20). matplotlib is imported inside generate_plots, so the
benchmark runs and reports without it; only --no-plots is then needed.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np


def generate_plots(full_report: dict, plots_dir: Path) -> list[Path]:
    """Generate publication-quality matplotlib comparison plots (lazy import, Agg backend)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plots_dir = Path(plots_dir)
    plots_dir.mkdir(parents=True, exist_ok=True)
    saved: list[Path] = []

    plt.rcParams.update({
        'figure.facecolor': '#ffffff',
        'axes.facecolor': '#f8fafc',
        'axes.grid': True,
        'grid.alpha': 0.35,
        'grid.linestyle': '--',
        'font.size': 9.5,
        'axes.titlesize': 10.5,
        'axes.titleweight': 'bold',
    })

    passes = full_report['passes']
    primary_key = 'pass_0005' if 'pass_0005' in passes else next(iter(passes))
    p_data = passes[primary_key]
    core_order = [
        ('ours_numpy', 'Ours (1-DoF numpy)', '#0284c7', '-', 2.2),
        ('kiss_merged_v002_extdeskew', 'KISS-ICP (v=0.02, ext deskew)', '#ea580c', '-', 1.8),
        ('small_gicp_map_4t', 'small_gicp GICP (map, 4t)', '#16a34a', '-', 1.8),
        ('small_plane_icp_map_4t', 'small_gicp PLANE_ICP (map, 4t)', '#9333ea', '--', 1.6),
        ('small_gicp_s2s_4t', 'small_gicp GICP (scan-to-scan)', '#dc2626', ':', 1.5),
    ]

    # ---- Plot 1: Trajectory error, velocity, and 6-DoF parasitic drift (pass_0005)
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.5), constrained_layout=True)
    fig.suptitle(f'LiDAR Motion Comparison vs Truth — {primary_key} (bg {p_data["empty_pass"]})', fontsize=13, fontweight='bold')
    ax_disp, ax_vel, ax_yz, ax_yaw = axes.ravel()

    t_win = p_data['plan']['motion_window_s']
    for ax in (ax_disp, ax_vel, ax_yz, ax_yaw):
        ax.axvline(t_win[0], color='#64748b', lw=0.9, ls=':')
        ax.axvline(t_win[1], color='#64748b', lw=0.9, ls=':')

    # Plot truth velocity reference
    ours_s = p_data['methods'].get('ours_numpy', {}).get('series')
    if ours_s:
        ax_vel.plot(ours_s['t'], ours_s['v_true'], color='#0f172a', lw=1.4, ls='--', label='Truth v(t)')

    for key, label, col, ls, lw in core_order:
        m = p_data['methods'].get(key)
        if not m or m.get('failed') or 'series' not in m:
            continue
        s = m['series']
        t = np.asarray(s['t'], float)
        ax_disp.plot(t, s['disp_err_mm'], color=col, ls=ls, lw=lw, label=label)
        v_arr = np.array([np.nan if v is None else v for v in s['v_est']], float)
        ax_vel.plot(t, v_arr, color=col, ls=ls, lw=lw, label=label)
        if key != 'ours_numpy':
            ax_yz.plot(t, s['y_mm'], color=col, ls=ls, lw=lw, label=f'{label} (Y)')
            ax_yaw.plot(t, s['yaw_deg'], color=col, ls=ls, lw=lw, label=label)

    ax_disp.axhline(0.0, color='#334155', lw=0.8)
    ax_disp.set_title('Along-Track Displacement Error (mm)')
    ax_disp.set_xlabel('Sim time t (s)')
    ax_disp.set_ylabel('s_est - s_true (mm)')
    ax_disp.legend(loc='best', fontsize=8)

    ax_vel.set_title('Estimated Along-Track Velocity (5-scan median)')
    ax_vel.set_xlabel('Sim time t (s)')
    ax_vel.set_ylabel('Velocity (m/s)')
    ax_vel.legend(loc='best', fontsize=8)

    ax_yz.axhline(0.0, color='#334155', lw=0.8)
    ax_yz.set_title('Parasitic Lateral Drift Y (6-DoF ICP; truth = 0 mm)')
    ax_yz.set_xlabel('Sim time t (s)')
    ax_yz.set_ylabel('Lateral Y (mm)')
    ax_yz.legend(loc='best', fontsize=8)

    ax_yaw.axhline(0.0, color='#334155', lw=0.8)
    ax_yaw.set_title('Parasitic Yaw Drift (6-DoF ICP; truth = 0 deg)')
    ax_yaw.set_xlabel('Sim time t (s)')
    ax_yaw.set_ylabel('Yaw (deg)')
    ax_yaw.legend(loc='best', fontsize=8)

    p1 = plots_dir / '01_icp_trajectory_velocity_drift.png'
    fig.savefig(p1, dpi=160)
    plt.close(fig)
    saved.append(p1)

    # ---- Plot 2: Dimensions error & Per-Period Runtime across methods (both passes if present)
    bar_methods = [
        ('ours_numpy', 'Ours\n(1-DoF)'),
        ('kiss_merged_v002_extdeskew', 'KISS\nv=0.02\next'),
        ('kiss_merged_v002_nodeskew', 'KISS\nv=0.02\nno-dsk'),
        ('kiss_merged_v002_nativedeskew', 'KISS\nv=0.02\nnative'),
        ('kiss_merged_v001_extdeskew', 'KISS\nv=0.01'),
        ('kiss_merged_v003_extdeskew', 'KISS\nv=0.03'),
        ('small_gicp_map_4t', 'GICP\nmap 4t'),
        ('small_gicp_map_1t', 'GICP\nmap 1t'),
        ('small_vgicp_map_4t', 'VGICP\nmap 4t'),
        ('small_plane_icp_map_4t', 'PLANE\nmap 4t'),
        ('small_gicp_s2s_4t', 'GICP\ns2s 4t'),
    ]
    present = [(k, lbl) for k, lbl in bar_methods if k in p_data['methods'] and not p_data['methods'][k].get('failed')]

    fig, (ax_dim, ax_rt) = plt.subplots(2, 1, figsize=(13.5, 8.2), constrained_layout=True)
    fig.suptitle(f'Cart Dimensions Error & CPU Runtime — {primary_key} (CPU-only, Option A Budget = 100 ms/period)',
                 fontsize=12.5, fontweight='bold')
    xs = np.arange(len(present))
    w = 0.25
    err_l, err_w, err_h = [], [], []
    reg_p50, reg_p95, per_p95 = [], [], []
    for k, _ in present:
        m = p_data['methods'][k]
        em = m['cart_cloud']['error_mm'] or [0.0, 0.0, 0.0]
        err_l.append(em[0]); err_w.append(em[1]); err_h.append(em[2])
        reg_p50.append(m['runtime_ms']['registration']['p50'] or 0.0)
        reg_p95.append(m['runtime_ms']['registration']['p95'] or 0.0)
        per_p95.append(m['runtime_ms']['per_period']['p95'] or 0.0)

    ax_dim.bar(xs - w, err_l, width=w, label='Length X err (mm)', color='#0284c7')
    ax_dim.bar(xs,     err_w, width=w, label='Width Y err (mm)', color='#f97316')
    ax_dim.bar(xs + w, err_h, width=w, label='Height Z err (mm)', color='#16a34a')
    ax_dim.axhline(0.0, color='#334155', lw=0.9)
    ax_dim.set_xticks(xs)
    ax_dim.set_xticklabels([lbl for _, lbl in present], fontsize=8.5)
    ax_dim.set_ylabel('Extent Error vs Truth BBox (mm)')
    ax_dim.set_title('Accumulated Cloud Extent p0.5–p99.5 Error vs Reference BBox [0.769, 0.941, 0.281] m')
    ax_dim.legend(loc='best', fontsize=8.5)

    ax_rt.bar(xs - w, reg_p50, width=w, label='Registration p50 (ms)', color='#38bdf8')
    ax_rt.bar(xs,     reg_p95, width=w, label='Registration p95 (ms)', color='#0369a1')
    ax_rt.bar(xs + w, per_p95, width=w, label='End-to-end period p95 (ms)', color='#f59e0b')
    ax_rt.axhline(20.0, color='#16a34a', lw=1.1, ls='--', label='Working LiDAR target (20 ms/scan)')
    ax_rt.axhline(100.0, color='#dc2626', lw=1.1, ls=':', label='Hard period budget (100 ms/period)')
    ax_rt.set_xticks(xs)
    ax_rt.set_xticklabels([lbl for _, lbl in present], fontsize=8.5)
    ax_rt.set_ylabel('CPU Time (ms)')
    ax_rt.set_title('Per-Call Registration & Per-Period Total CPU Runtime (Desktop AMD64, No GPU)')
    ax_rt.legend(loc='best', fontsize=8.5, ncol=2)

    p2 = plots_dir / '02_icp_dimensions_and_runtime.png'
    fig.savefig(p2, dpi=160)
    plt.close(fig)
    saved.append(p2)

    # ---- Plot 3: Stress suite & Single-stream / Pass-0007 cross-check
    stress = p_data.get('stress') or {}
    if stress:
        s_names = list(stress.keys())
        m_list = [
            ('ours_numpy', 'Ours (1-DoF)', '#0284c7'),
            ('kiss_merged_v002_extdeskew', 'KISS-ICP (v=0.02)', '#ea580c'),
            ('small_gicp_map_4t', 'small_gicp GICP', '#16a34a'),
            ('small_plane_icp_map_4t', 'small_gicp PLANE_ICP', '#9333ea'),
        ]
        fig, (ax_sdisp, ax_svel) = plt.subplots(1, 2, figsize=(13.5, 5.2), constrained_layout=True)
        fig.suptitle(f'Robustness Stress Suite — {primary_key} (Sparse, Dropout, Sensor Blackout, 2x Speed)',
                     fontsize=12.5, fontweight='bold')
        sx = np.arange(len(s_names))
        bw = 0.2
        for i, (mk, mlbl, mcol) in enumerate(m_list):
            d_vals, v_vals, fails = [], [], []
            for sn in s_names:
                ev = stress[sn]['methods'].get(mk) or {}
                failed = bool(ev.get('failed'))
                d = (ev.get('displacement_m') or {}).get('motion', {}).get('rmse')
                v = (ev.get('velocity_mps') or {}).get('interior', {}).get('rmse')
                fails.append(failed or d is None)
                d_vals.append(d * 1e3 if (not failed and d is not None) else 0.0)
                v_vals.append(v * 1e3 if (not failed and v is not None) else 0.0)
            offs = (i - 1.5) * bw
            ax_sdisp.bar(sx + offs, d_vals, width=bw, label=mlbl, color=mcol)
            ax_svel.bar(sx + offs, v_vals, width=bw, label=mlbl, color=mcol)
            for j, is_fail in enumerate(fails):
                if is_fail:
                    ax_sdisp.text(sx[j] + offs, 1.35, 'FAIL', color='#dc2626', fontsize=7.5,
                                  fontweight='bold', ha='center', va='bottom', rotation=90)
                    ax_svel.text(sx[j] + offs, 1.25, 'FAIL', color='#dc2626', fontsize=7.5,
                                 fontweight='bold', ha='center', va='bottom', rotation=90)
                else:
                    if d_vals[j] >= 50.0:
                        ax_sdisp.text(sx[j] + offs, d_vals[j] * 1.12, f'{d_vals[j]:.0f}',
                                      fontsize=7.2, ha='center', va='bottom', color='#1e293b')
                    if v_vals[j] >= 20.0:
                        ax_svel.text(sx[j] + offs, v_vals[j] * 1.12, f'{v_vals[j]:.0f}',
                                     fontsize=7.2, ha='center', va='bottom', color='#1e293b')

        short_s = [n.replace('_', '\n') for n in s_names]
        ax_sdisp.set_yscale('log')
        ax_sdisp.set_ylim(1.0, 500.0)
        ax_sdisp.set_xticks(sx); ax_sdisp.set_xticklabels(short_s, fontsize=8.5)
        ax_sdisp.set_ylabel('Displacement RMSE (mm, log scale)')
        ax_sdisp.set_title('Along-Track Displacement RMSE Under Stress')
        ax_sdisp.legend(loc='upper right', fontsize=8)

        ax_svel.set_yscale('log')
        ax_svel.set_ylim(1.0, 500.0)
        ax_svel.set_xticks(sx); ax_svel.set_xticklabels(short_s, fontsize=8.5)
        ax_svel.set_ylabel('Interior Velocity RMSE (mm/s, log scale)')
        ax_svel.set_title('Interior Velocity RMSE [1.5, 6.9] s Under Stress')
        ax_svel.legend(loc='upper right', fontsize=8)

        p3 = plots_dir / '03_icp_stress_robustness.png'
        fig.savefig(p3, dpi=160)
        plt.close(fig)
        saved.append(p3)

    return saved
