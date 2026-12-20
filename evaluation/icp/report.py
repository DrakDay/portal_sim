"""Markdown report of the offline ICP benchmark.

Split out of evaluation/icp_benchmark.py (2026-12-20). Formatting only: it reads the report dict the
benchmark assembled and returns text, so it needs neither numpy nor a run on disk.
"""
from __future__ import annotations


def _fmt_num(val, digits=2, scale=1.0) -> str:
    if val is None:
        return '—'
    return f'{float(val) * scale:.{digits}f}'


def format_markdown_report(full_report: dict) -> str:
    env = full_report['environment']
    L = [
        '# KISS-ICP & small_gicp Comparison Benchmark Report',
        '',
        f"- **Platform:** {env['platform']} · Python {env['python']} (CPU only, no Isaac Sim / no GPU)",
        f"- **Packages:** numpy {env['packages']['numpy']} · kiss-icp {env['packages']['kiss-icp']} · "
        f"small-gicp {env['packages']['small-gicp']} · matplotlib {env['packages']['matplotlib']}",
        f"- **Experiment config:** `{full_report['experiment_file']}`",
        '',
    ]

    for p_key, p_data in full_report['passes'].items():
        pur = p_data['foreground_purity']
        L.extend([
            f"## {p_key} (background `{p_data['empty_pass']}`)",
            '',
            f"- **Plan:** speed `{p_data['plan']['speed_mps']}` m/s, x `{p_data['plan']['x_start']}..{p_data['plan']['x_end']}` m, "
            f"motion window `{p_data['plan']['motion_window_s']}` s",
            f"- **Foreground purity (truth):** `{pur['foreground_cart_share']:.4%}` "
            f"({pur['foreground_cart_points']}/{pur['foreground_points']} corridor foreground points are cart; "
            f"non-cart: `{pur['non_cart_breakdown']}`)",
            '',
            '| Method | Mode | Disp RMSE / Off-Inv / End Drift (mm) | Stop Drift (mm) | Vel RMSE / Max [1.5,6.9] (m/s) | Entry / Exit Vel RMSE (m/s) | Max \\|Y\\| / \\|Z\\| (mm) | Max Yaw (deg) | Extent Err L/W/H (mm) | Reg p50/p95 (ms) | Period p95/max (ms) |',
            '|---|---|---|---|---|---|---|---|---|---|---|',
        ])
        for m_name, ev in p_data['methods'].items():
            if ev.get('failed'):
                L.append(f'| `{m_name}` | {ev.get("spec", {}).get("mode", "—")} | FAILED | — | — | — | — | — | — | — | — |')
                continue
            dm = ev['displacement_m']
            vm = ev['velocity_mps']
            p6 = ev['parasitic_6dof']
            cc = ev['cart_cloud']
            rt = ev['runtime_ms']
            mode_str = ev['spec'].get('mode', '—')
            disp_s = (f"{_fmt_num(dm['motion']['rmse'], 2, 1e3)} / {_fmt_num(dm['offset_invariant']['rmse'], 2, 1e3)} / "
                      f"{_fmt_num(dm['end_drift_mm'], 2)}")
            vel_s = f"{_fmt_num(vm['interior']['rmse'], 4)} / {_fmt_num(vm['interior']['max_abs'], 4)}"
            ee_s = f"{_fmt_num(vm['entry']['rmse'], 4)} / {_fmt_num(vm['exit']['rmse'], 4)}"
            yz_s = f"{_fmt_num(p6['lateral_y_mm']['max_abs'], 2)} / {_fmt_num(p6['vertical_z_mm']['max_abs'], 2)}"
            yaw_s = _fmt_num(p6['yaw_deg']['max_abs'], 3)
            ext_s = '—' if not cc['error_mm'] else f"{cc['error_mm'][0]:+.1f} / {cc['error_mm'][1]:+.1f} / {cc['error_mm'][2]:+.1f}"
            reg_s = f"{_fmt_num(rt['registration']['p50'], 2)} / {_fmt_num(rt['registration']['p95'], 2)}"
            per_s = f"{_fmt_num(rt['per_period']['p95'], 2)} / {_fmt_num(rt['per_period']['max'], 2)}"
            L.append(f'| `{m_name}` | {mode_str} | {disp_s} | {_fmt_num(dm["stop_tail_drift_mm"], 2)} | {vel_s} | {ee_s} | {yz_s} | {yaw_s} | {ext_s} | {reg_s} | {per_s} |')
        L.append('')

        if p_data.get('stress'):
            L.extend([
                f'### Stress Suite — {p_key}',
                '',
                '| Stress Case | Method | Disp RMSE / End Drift (mm) | Vel RMSE [1.5,6.9] (m/s) | Max \\|Y\\| (mm) | Max Yaw (deg) | Extent Err L/W/H (mm) |',
                '|---|---|---|---|---|---|---|',
            ])
            for s_name, s_data in p_data['stress'].items():
                for m_name, ev in s_data['methods'].items():
                    if ev.get('failed'):
                        L.append(f'| `{s_name}` | `{m_name}` | FAILED | — | — | — | — |')
                        continue
                    dm = ev['displacement_m']
                    vm = ev['velocity_mps']
                    p6 = ev['parasitic_6dof']
                    cc = ev['cart_cloud']
                    ext_s = '—' if not cc['error_mm'] else f"{cc['error_mm'][0]:+.1f} / {cc['error_mm'][1]:+.1f} / {cc['error_mm'][2]:+.1f}"
                    L.append(
                        f"| `{s_name}` | `{m_name}` | {_fmt_num(dm['motion']['rmse'], 2, 1e3)} / {_fmt_num(dm['end_drift_mm'], 2)} | "
                        f"{_fmt_num(vm['interior']['rmse'], 4)} | {_fmt_num(p6['lateral_y_mm']['max_abs'], 2)} | "
                        f"{_fmt_num(p6['yaw_deg']['max_abs'], 3)} | {ext_s} |"
                    )
            L.append('')

    return '\n'.join(L) + '\n'
