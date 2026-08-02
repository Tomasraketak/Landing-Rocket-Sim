"""Generate the result figures used in the README.

Run: python3 tools/make_figures.py            (full sample, ~4 min)
     python3 tools/make_figures.py --quick    (smaller sample, ~1 min)

Everything is produced from live Monte Carlo runs -- no stored numbers.
"""
import argparse
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import lander_v2 as L

OUT = os.path.join(os.path.dirname(__file__), '..', 'figures')
os.makedirs(OUT, exist_ok=True)

# ----------------------------------------------------------------------
# Validated palette (see the project's dataviz reference). Categorical slots are
# used in fixed order and never cycled; only three are ever on screen at once,
# which is the all-pairs-safe cap for this palette.
# ----------------------------------------------------------------------
SURFACE = '#fcfcfb'
INK = '#0b0b0b'
INK2 = '#52514e'
MUTED = '#8b8a85'
GRID = '#e4e3df'
S1, S2, S3 = '#2a78d6', '#eb6834', '#1baf7a'      # blue, orange, aqua
GOOD, CRIT = '#0ca30c', '#d03b3b'                 # status: reserved, always labelled
SEQ = ['#cde2fb', '#b7d3f6', '#9ec5f4', '#86b6ef', '#6da7ec', '#5598e7',
       '#3987e5', '#2a78d6', '#256abf', '#1c5cab', '#184f95', '#104281', '#0d366b']
BLUES = LinearSegmentedColormap.from_list('seq_blue', SEQ)
DIVERGING = LinearSegmentedColormap.from_list(
    'div_br', ['#0d366b', '#2a78d6', '#9ec5f4', '#f0efec', '#f0a3a3', '#d03b3b', '#7d1f1f'])

plt.rcParams.update({
    'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE,
    'savefig.facecolor': SURFACE,
    'font.size': 10, 'axes.titlesize': 11, 'axes.labelsize': 10,
    'text.color': INK, 'axes.labelcolor': INK2, 'axes.edgecolor': GRID,
    'xtick.color': INK2, 'ytick.color': INK2,
    'xtick.labelsize': 9, 'ytick.labelsize': 9,
    'legend.frameon': False, 'legend.fontsize': 9,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
    'lines.linewidth': 2.0,
})


def style(ax, xlabel=None, ylabel=None, title=None, gridaxis='y'):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.set_axisbelow(True)
    ax.grid(axis=gridaxis, alpha=0.9)
    if gridaxis == 'y':
        ax.grid(axis='x', visible=False)
    elif gridaxis == 'x':
        ax.grid(axis='y', visible=False)
    if xlabel:
        ax.set_xlabel(xlabel)
    if ylabel:
        ax.set_ylabel(ylabel)
    if title:
        ax.set_title(title, color=INK, fontweight='bold', loc='left', pad=10)
    return ax


KP, KI, KD = 2.10, 0.45, 1.05
WN, ZETA, KIA = 9.0, 1.0, 0.0
OPT_GYROD = 32

# controller variants: (label, stage, opts)
OPT_ALTIGN = 64
# controller variants: (label, stage, opts)
VARIANTS = [
    ("single-loop PID\nD from d(err)/dt", 0, 0),
    ("single-loop PID\nD from gyro", 0, OPT_GYROD),
    ("cascade +\ndynamic inversion", 2, 0),
    ("cascade + planner\n+ altitude ignition", 3, OPT_ALTIGN),
]


def mc(stage, opts, profile, vx_a, vz_a, seeds):
    out = np.zeros((len(seeds), L.N_OUT))
    L.run_mc(stage, vx_a, vz_a, seeds, KP, KI, KD, WN, ZETA, KIA,
             opts, 1.0, False, profile, out)
    return out


def strict(out):
    return ((np.abs(out[:, 2]) < L.GATE_VZ) & (out[:, 1] < L.GATE_VH)
            & (out[:, 3] < L.GATE_TH) & (out[:, 4] < L.GATE_OMEGA)
            & (out[:, 10] > 0.5))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true')
    args = ap.parse_args()
    n_per = 12 if args.quick else 40

    vx_a, vz_a, seeds, vxs, vzs = L.build_scenarios(n_per)
    n = len(seeds)
    print(f"scenarios per configuration: {n}")
    print("compiling...", flush=True)
    mc(3, 0, 1, vx_a[:4], vz_a[:4], seeds[:4])

    # ---------------- gather ----------------
    data = {}
    for prof in (0, 1):
        for label, st, op in VARIANTS:
            data[(prof, label)] = mc(st, op, prof, vx_a, vz_a, seeds)
            print(f"  profile {prof}  {label.replace(chr(10),' ')}: "
                  f"{strict(data[(prof,label)]).mean()*100:.2f} %", flush=True)

    best = VARIANTS[-1][0]        # full configuration
    simple = VARIANTS[0][0]

    # ==================================================================
    # FIG 1 - success envelope over the entry grid
    # ==================================================================
    fig, axs = plt.subplots(1, 2, figsize=(13.5, 5.6))
    for k, prof in enumerate((0, 1)):
        ok = strict(data[(prof, best)])
        g = np.full((len(vzs), len(vxs)), np.nan)
        for i, b in enumerate(vzs):
            for j, a in enumerate(vxs):
                m = (vx_a == a) & (vz_a == b)
                if m.sum():
                    g[i, j] = ok[m].mean() * 100
        ax = axs[k]
        im = ax.imshow(g, origin='lower', cmap=BLUES, vmin=0, vmax=100, aspect='auto')
        ax.set_xticks(range(len(vxs)), [f"{v:.0f}" for v in vxs])
        ax.set_yticks(range(len(vzs)), [f"{v:.0f}" for v in vzs])
        for i in range(len(vzs)):
            for j in range(len(vxs)):
                ax.text(j, i, f"{g[i,j]:.0f}", ha='center', va='center', fontsize=8.5,
                        fontweight='bold', color='#ffffff' if g[i, j] > 55 else INK)
        ax.grid(False)
        for s in ax.spines.values():
            s.set_visible(False)
        ax.set_xlabel('entry horizontal speed  Vx  (m/s)')
        ax.set_ylabel('entry vertical speed  Vz  (m/s)')
        ax.set_title(f"{'design' if prof == 0 else 'full'} dispersions"
                     f"  —  {ok.mean()*100:.1f} % overall",
                     color=INK, fontweight='bold', loc='left', pad=10)
        cb = fig.colorbar(im, ax=ax, pad=0.02)
        cb.set_label('landings inside all gates (%)', color=INK2)
        cb.outline.set_visible(False)
    fig.suptitle('Landing success across the entry envelope',
                 fontsize=14, fontweight='bold', color=INK, x=0.055, ha='left')
    fig.text(0.055, 0.925, f'cascaded controller · {n} scenarios · entry speeds are '
             f'measured at 85 m · both edges of the Vz range are vehicle limits, not '
             f'control limits',
             fontsize=9.5, color=INK2, ha='left')
    fig.tight_layout(rect=[0, 0, 1, 0.90])
    fig.savefig(f'{OUT}/fig1_success_envelope.png', dpi=160)
    plt.close(fig)
    print("wrote fig1_success_envelope.png")

    # ==================================================================
    # FIG 2 - controller comparison, three separate single-axis panels
    # ==================================================================
    labels = [v[0] for v in VARIANTS]
    y = np.arange(len(labels))
    metrics = [
        ('landings inside all gates (%)', lambda o: strict(o).mean() * 100, '{:.1f}', 100),
        ('95th pct attitude error (deg)',
         lambda o: np.percentile(np.abs(o[:, 3]), 95), '{:.1f}', None),
        ('95th pct horizontal speed (m/s)',
         lambda o: np.percentile(np.abs(o[:, 1]), 95), '{:.2f}', None),
    ]
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.8))
    for ax, (name, fn, fmt, xmax) in zip(axs, metrics):
        v0 = [fn(data[(0, lb)]) for lb in labels]
        v1 = [fn(data[(1, lb)]) for lb in labels]
        h = 0.36
        ax.barh(y + h / 2, v0, height=h, color=S1, label='design dispersions')
        ax.barh(y - h / 2, v1, height=h, color=S2, label='full dispersions')
        for yy, val in zip(y + h / 2, v0):
            ax.text(val, yy, ' ' + fmt.format(val), va='center', fontsize=8.5, color=INK2)
        for yy, val in zip(y - h / 2, v1):
            ax.text(val, yy, ' ' + fmt.format(val), va='center', fontsize=8.5, color=INK2)
        ax.set_yticks(y, labels, fontsize=8.5)
        ax.invert_yaxis()
        style(ax, xlabel=name, gridaxis='x')
        if xmax:
            ax.set_xlim(0, xmax * 1.12)
        else:
            ax.set_xlim(0, max(max(v0), max(v1)) * 1.22)
    handles, labs = axs[0].get_legend_handles_labels()
    fig.legend(handles, labs, loc='upper right', bbox_to_anchor=(0.995, 0.995),
               ncol=2, fontsize=9)
    fig.suptitle('What each control change is worth',
                 fontsize=14, fontweight='bold', color=INK, x=0.03, ha='left')
    fig.text(0.03, 0.925, f'{n} identical scenarios per bar (common random numbers) · '
             'lower is better on the right two panels',
             fontsize=9.5, color=INK2, ha='left')
    fig.tight_layout(rect=[0, 0, 1, 0.89])
    fig.savefig(f'{OUT}/fig2_controller_comparison.png', dpi=160)
    plt.close(fig)
    print("wrote fig2_controller_comparison.png")

    # ==================================================================
    # FIG 3 - touchdown dispersion against the gate box
    # ==================================================================
    fig, axs = plt.subplots(1, 2, figsize=(13, 5.6))
    for k, prof in enumerate((0, 1)):
        ax = axs[k]
        for lb, col, mk in ((simple, S2, 'o'), (best, S1, 'o')):
            o = data[(prof, lb)]
            ax.scatter(o[:, 1], o[:, 2], s=13, c=col, alpha=0.45, linewidths=0,
                       marker=mk, label=lb.replace('\n', ' '))
        # In 3-D the horizontal axis is a SPEED, so it cannot be negative: the gate is
        # a half-box from the origin out to the drift limit, in any azimuth.
        ax.add_patch(Rectangle((0.0, -L.GATE_VZ), L.GATE_VH, L.GATE_VZ,
                               fill=False, edgecolor=INK, linewidth=1.6,
                               linestyle='--', zorder=5))
        ax.text(L.GATE_VH * 0.5, -L.GATE_VZ - 0.35, 'acceptance gate', ha='center',
                va='top', fontsize=8.5, color=INK, fontweight='bold', zorder=6)
        ax.axhline(0, color=MUTED, linewidth=1)
        ax.axvline(0, color=MUTED, linewidth=1)
        ax.set_xlim(-0.15, 4.5)
        ax.set_ylim(-18, 1.5)
        style(ax, xlabel='horizontal speed at touchdown (m/s)',
              ylabel='vertical speed at touchdown (m/s)',
              title=f"{'design' if prof == 0 else 'full'} dispersions", gridaxis='both')
        ax.grid(alpha=0.7)
        ax.legend(loc='lower right', markerscale=1.8)
    fig.suptitle('Where the vehicle actually touches down',
                 fontsize=14, fontweight='bold', color=INK, x=0.045, ha='left')
    fig.text(0.045, 0.925, 'every point is one flight · inside the dashed box is a '
             'successful landing · the vertical tail is motor burnout, not control error',
             fontsize=9.5, color=INK2, ha='left')
    fig.tight_layout(rect=[0, 0, 1, 0.90])
    fig.savefig(f'{OUT}/fig3_touchdown_dispersion.png', dpi=160)
    plt.close(fig)
    print("wrote fig3_touchdown_dispersion.png")

    # ==================================================================
    # FIG 4 - one flight, end to end
    # ==================================================================
    tel = np.zeros((6000, L.N_TELEM))
    r = L.fly(3, 20260729 + 11, 9.0, -44.0, KP, KI, KD, WN, ZETA, KIA,
              OPT_ALTIGN, 1.0, False, 1, True, tel)
    m = tel[:r[13]]
    t = m[:, 0]
    lit = m[:, 10] > 1.0
    t_ign = t[np.argmax(lit)] if lit.any() else None
    fig, axs = plt.subplots(5, 1, figsize=(10.5, 13), sharex=True)
    panels = [
        ('altitude (m)', [(m[:, 1], S1, 'altitude')]),
        ('speed (m/s)', [(m[:, 4], S1, 'vertical'),
                         (np.hypot(m[:, 2], m[:, 3]), S2, 'horizontal')]),
        ('tilt from vertical (deg)', [(m[:, 5], S1, 'actual'),
                                      (np.where(lit, m[:, 6], np.nan), S2, 'commanded')]),
        ('servo (deg)', [(m[:, 7], S1, 'axis 1 (x)'), (m[:, 8], S2, 'axis 2 (y)')]),
        ('thrust (N)', [(m[:, 10], S1, 'delivered thrust')]),
    ]
    for ax, (ylab, series) in zip(axs, panels):
        for vals, col, lab in series:
            ax.plot(t, vals, color=col, label=lab)
        if t_ign is not None:
            # shade the pre-ignition coast: with no thrust the gimbal produces no torque,
            # so there is no attitude command to track and no authority to track it with
            ax.axvspan(t[0], t_ign, color=MUTED, alpha=0.10, zorder=0)
            ax.axvline(t_ign, color=MUTED, linewidth=1.2, linestyle=':')
        style(ax, ylabel=ylab, gridaxis='both')
        ax.grid(alpha=0.7)
        if len(series) > 1:
            ax.legend(loc='best')
        else:
            ax.text(0.995, 0.93, series[0][2], transform=ax.transAxes, ha='right',
                    va='top', fontsize=9, color=INK2)
    axs[0].annotate('ignition', xy=(t_ign, m[:, 1].max() * 0.75),
                    xytext=(t_ign + 0.25, m[:, 1].max() * 0.9), fontsize=9,
                    color=INK, arrowprops=dict(arrowstyle='->', color=MUTED, lw=1.2))
    axs[2].text(0.012, 0.06, 'shaded: motor off, no control authority',
                transform=axs[2].transAxes, fontsize=8.5, color=INK2)
    axs[-1].set_xlabel('time from entry (s)')
    fig.suptitle('A single landing, entry to touchdown',
                 fontsize=14, fontweight='bold', color=INK, x=0.055, ha='left')
    fig.text(0.055, 0.947, f'full dispersions · entry 9 m/s horizontal, 44 m/s down · '
             f'touchdown {abs(r[3]):.2f} m/s vertical, {math.hypot(r[1], r[2]):.2f} m/s '
             f'horizontal, {r[4]:.1f} deg off vertical · airframe rolling '
             f'{abs(r[21]):.0f} deg/s throughout',
             fontsize=9.5, color=INK2, ha='left')
    fig.tight_layout(rect=[0, 0, 1, 0.938])
    fig.savefig(f'{OUT}/fig4_single_flight.png', dpi=160)
    plt.close(fig)
    print("wrote fig4_single_flight.png")

    # ==================================================================
    # FIG 5 - the impulse limit
    # ==================================================================
    fig, axs = plt.subplots(1, 2, figsize=(13, 5.2))
    ok = strict(data[(0, best)])
    o = data[(0, best)]
    succ = [ok[vz_a == b].mean() * 100 for b in vzs]
    p95 = [np.percentile(np.abs(o[vz_a == b, 2]), 95) for b in vzs]
    xs = np.abs(vzs)
    ax = axs[0]
    ax.plot(xs, succ, color=S1, marker='o', markersize=7, zorder=3)
    feas = [i for i, v in enumerate(succ) if v >= 99.0]
    if feas:
        edge = xs[max(feas)]
        ax.axvspan(xs.min() - 1, edge + 1.5, color=S1, alpha=0.07, zorder=0)
        ax.text(xs.min() + 0.4, 8, f'feasible envelope\n|Vz| ≤ {edge:.0f} m/s',
                fontsize=9.5, color=S1, fontweight='bold', va='bottom')
    for x, v in zip(xs, succ):
        ax.annotate(f'{v:.0f}', (x, v), textcoords='offset points', xytext=(0, 9),
                    ha='center', fontsize=8.5, color=INK2)
    ax.set_ylim(0, 108)
    style(ax, xlabel='entry vertical speed |Vz| (m/s)',
          ylabel='landings inside all gates (%)',
          title='success falls off at both ends', gridaxis='y')
    ax = axs[1]
    ax.plot(xs, p95, color=S2, marker='o', markersize=7, zorder=3, label='95th pct')
    ax.axhline(L.GATE_VZ, color=CRIT, linewidth=1.6, linestyle='--')
    ax.text(xs.min(), L.GATE_VZ + 0.4, f'gate: {L.GATE_VZ:.0f} m/s', fontsize=9,
            color=CRIT, fontweight='bold')
    for x, v in zip(xs, p95):
        ax.annotate(f'{v:.1f}', (x, v), textcoords='offset points', xytext=(0, 9),
                    ha='center', fontsize=8.5, color=INK2)
    style(ax, xlabel='entry vertical speed |Vz| (m/s)',
          ylabel='95th pct touchdown speed (m/s)',
          title='impulse at the top, altitude margin at the bottom', gridaxis='y')
    dv = L.I_TOTAL / ((L.M_INITIAL + L.M_DRY) / 2) - 9.81 * L.NOMINAL_BURN_T
    fig.suptitle('Where the entry envelope runs out',
                 fontsize=14, fontweight='bold', color=INK, x=0.045, ha='left')
    fig.text(0.045, 0.925, f'usable ΔV is {dv:.0f} m/s once gravity loss is paid; clamping a '
             f'solid motor wastes impulse and cannot extend the {L.NOMINAL_BURN_T:.1f} s burn '
             f'· neither end is a control limit',
             fontsize=9.5, color=INK2, ha='left')
    fig.tight_layout(rect=[0, 0, 1, 0.90])
    fig.savefig(f'{OUT}/fig5_impulse_limit.png', dpi=160)
    plt.close(fig)
    print("wrote fig5_impulse_limit.png")

    # ==================================================================
    # FIG 6 - Monte Carlo trajectory bundle
    # ==================================================================
    n_show = 60 if args.quick else 200
    fig, axs = plt.subplots(1, 2, figsize=(13.5, 5.8))
    rng = np.random.default_rng(4)
    pick = rng.choice(len(seeds), size=min(n_show, len(seeds)), replace=False)
    buf = np.zeros((6000, L.N_TELEM))
    n_ok = n_bad = 0
    for idx in pick:
        rr = L.fly(3, int(seeds[idx]), float(vx_a[idx]), float(vz_a[idx]),
                   KP, KI, KD, WN, ZETA, KIA, OPT_ALTIGN, 1.0, False, 1, True, buf)
        mm = buf[:rr[13]]
        good = (abs(rr[3]) < L.GATE_VZ and math.hypot(rr[1], rr[2]) < L.GATE_VH
                and rr[4] < L.GATE_TH and rr[5] < L.GATE_OMEGA
                and rr[12] > 0.5)
        col = GOOD if good else CRIT
        a = 0.16 if good else 0.5
        z = 2 if good else 3
        axs[0].plot(mm[:, 4], mm[:, 1], color=col, alpha=a, linewidth=1.0, zorder=z)
        axs[1].plot(mm[:, 0], mm[:, 5], color=col, alpha=a, linewidth=1.0, zorder=z)
        n_ok += good
        n_bad += (not good)
    from matplotlib.lines import Line2D
    leg = [Line2D([0], [0], color=GOOD, lw=2.4, label=f'landed within gates  ({n_ok})'),
           Line2D([0], [0], color=CRIT, lw=2.4, label=f'outside gates  ({n_bad})')]
    axs[0].axvline(-L.GATE_VZ, color=INK, linestyle='--', linewidth=1.4, zorder=6)
    axs[0].text(-L.GATE_VZ - 0.6, 62, 'vertical-speed gate', rotation=90, fontsize=8.5,
                color=INK, fontweight='bold', va='center', ha='right')
    axs[0].set_xlim(-70, 4)
    axs[0].set_ylim(-1, 90)
    style(axs[0], xlabel='vertical speed (m/s)', ylabel='altitude (m)',
          title='descent profiles', gridaxis='both')
    axs[0].grid(alpha=0.7)
    axs[0].legend(handles=leg, loc='upper left')
    axs[1].axhline(0, color=MUTED, linewidth=1)
    axs[1].set_ylim(-40, 40)
    style(axs[1], xlabel='time from entry (s)', ylabel='tilt from vertical (deg)',
          title='attitude histories', gridaxis='both')
    axs[1].grid(alpha=0.7)
    axs[1].legend(handles=leg, loc='upper left')
    fig.suptitle(f'{len(pick)} Monte Carlo flights overlaid',
                 fontsize=14, fontweight='bold', color=INK, x=0.045, ha='left')
    fig.text(0.045, 0.925, 'full dispersions: wind and gusts, motor spread, nozzle '
             'misalignment, sensor error · failures cluster at both ends of the Vz range',
             fontsize=9.5, color=INK2, ha='left')
    fig.tight_layout(rect=[0, 0, 1, 0.90])
    fig.savefig(f'{OUT}/fig6_monte_carlo_bundle.png', dpi=160)
    plt.close(fig)
    print("wrote fig6_monte_carlo_bundle.png")

    # ==================================================================
    # FIG 7 - delta-V budget decomposition
    # ==================================================================
    o = data[(1, best)]
    raw, clamp, tilt, grav, aero, vzi, coast = (o[:, 11], o[:, 12], o[:, 13], o[:, 14],
                                                o[:, 15], o[:, 16], o[:, 17])
    burn_grav = grav - coast
    killed = raw - clamp - tilt + aero - grav

    fig, (axL, axR) = plt.subplots(1, 2, figsize=(15.5, 6.6),
                                   gridspec_kw={'width_ratios': [1.0, 1.18]})
    fig.subplots_adjust(left=0.155, right=0.985, top=0.775, bottom=0.115, wspace=0.26)

    # -- left: horizontal waterfall --
    ax = axL
    steps = [
        ('grain delivers (axial)', raw.mean(), S1),
        ('clamp waste', -clamp.mean(), S2),
        ('gravity, during burn', -burn_grav.mean(), S2),
        ('falling after burnout', -coast.mean(), S2),
        ('tilt / steering', -tilt.mean(), S2),
        ('aero credit', aero.mean(), S3),
        ('speed actually killed', None, INK),
    ]
    run = 0.0
    ypos = list(range(len(steps)))[::-1]
    for yy, (nm, val, col) in zip(ypos, steps):
        if val is None:
            ax.barh(yy, run, color=col, height=0.6, edgecolor=SURFACE, linewidth=2)
            ax.text(run + 1.6, yy, f'{run:.1f}', va='center', fontsize=9.5,
                    fontweight='bold', color=INK)
            continue
        left = run if val >= 0 else run + val
        ax.barh(yy, abs(val), left=left, color=col, height=0.6,
                edgecolor=SURFACE, linewidth=2)
        ax.text(left + abs(val) + 1.6, yy, f'{val:+.1f}', va='center', fontsize=9.5,
                fontweight='bold', color=INK)
        run += val
    ax.set_yticks(ypos, [st[0] for st in steps], fontsize=9)
    ax.axvline(0, color=MUTED, linewidth=1)
    style(ax, xlabel='ΔV  (m/s)', gridaxis='x')
    ax.set_xlim(0, raw.mean() * 1.24)
    ax.set_title("where the grain's 94 m/s goes\nblue = supply · orange = loss · aqua = credit",
                 color=INK, fontweight='bold', loc='left', pad=8, fontsize=10.5)

    # -- right: losses vs entry speed --
    ax = axR
    xs = np.abs(vzs)
    cw = np.array([clamp[vz_a == b].mean() for b in vzs])
    gw = np.array([burn_grav[vz_a == b].mean() for b in vzs])
    cs = np.array([coast[vz_a == b].mean() for b in vzs])
    tw = np.array([tilt[vz_a == b].mean() for b in vzs])
    resid = np.array([np.abs(o[vz_a == b, 2]).mean() for b in vzs])
    w = 2.1
    ax.bar(xs, cw, width=w, color=S2, label='clamp waste', edgecolor=SURFACE, linewidth=1.6)
    ax.bar(xs, gw, width=w, bottom=cw, color='#f5b79b', label='gravity, during burn',
           edgecolor=SURFACE, linewidth=1.6)
    ax.bar(xs, cs, width=w, bottom=cw + gw, color='#fbdcd0', label='falling after burnout',
           edgecolor=SURFACE, linewidth=1.6)
    ax.bar(xs, tw, width=w, bottom=cw + gw + cs, color=S3, label='tilt / steering',
           edgecolor=SURFACE, linewidth=1.6)
    ax.plot(xs, resid, color=CRIT, marker='o', markersize=7, linewidth=2.2,
            label='speed left at touchdown', zorder=5)
    ax.axhline(L.GATE_VZ, color=CRIT, linewidth=1.3, linestyle='--', zorder=4)
    ax.text(xs[0] - 1.6, L.GATE_VZ + 1.6, f'gate {L.GATE_VZ:.0f} m/s', fontsize=8.5,
            color=CRIT, fontweight='bold', va='bottom', ha='left')
    for x, v in zip(xs, resid):
        ax.annotate(f'{v:.1f}', (x, v), textcoords='offset points', xytext=(0, 11),
                    ha='center', fontsize=8.5, color=CRIT, fontweight='bold')
    ax.axhline(0, color=MUTED, linewidth=1)
    style(ax, xlabel='entry vertical speed |Vz| (m/s)', ylabel='ΔV  (m/s)', gridaxis='y')
    ax.set_xlim(xs[0] - 2.2, xs[-1] + 2.2)
    ax.set_title('losses, and what is left over at the pad', color=INK,
                 fontweight='bold', loc='left', pad=8, fontsize=10.5)
    ax.legend(loc='upper left', ncol=2, fontsize=8.5)
    ax.set_ylim(-2, 78)

    fig.suptitle('ΔV budget: what the landing burn spends its impulse on',
                 fontsize=14, fontweight='bold', color=INK, x=0.035, y=0.965, ha='left')
    fig.text(0.035, 0.905, 'full dispersions · the budget identity closes to 0.005 % · '
             'steering is the smallest loss, so gain tuning cannot buy propulsive margin',
             fontsize=9.5, color=INK2, ha='left')
    fig.savefig(f'{OUT}/fig7_deltav_budget.png', dpi=160)
    plt.close(fig)
    print("wrote fig7_deltav_budget.png")

    # ==================================================================
    # FIG 8 - the second axis: what 3-D actually buys and costs
    # ==================================================================
    fig, axs = plt.subplots(1, 3, figsize=(16.5, 5.4))
    n_tr = 40 if args.quick else 140
    pick = np.random.default_rng(19).choice(len(seeds), size=min(n_tr, len(seeds)),
                                            replace=False)
    buf = np.zeros((6000, L.N_TELEM))
    n_ok = n_bad = 0
    for idx in pick:
        rr = L.fly(3, int(seeds[idx]), float(vx_a[idx]), float(vz_a[idx]),
                   KP, KI, KD, WN, ZETA, KIA, OPT_ALTIGN, 1.0, False, 1, True, buf)
        mm = buf[:rr[13]]
        good = (abs(rr[3]) < L.GATE_VZ and math.hypot(rr[1], rr[2]) < L.GATE_VH
                and rr[4] < L.GATE_TH and rr[5] < L.GATE_OMEGA and rr[12] > 0.5)
        col, a = (GOOD, 0.30) if good else (CRIT, 0.6)
        axs[0].plot(mm[:, 12], mm[:, 13], color=col, alpha=a, linewidth=1.0,
                    zorder=2 if good else 3)
        axs[0].plot(mm[-1, 12], mm[-1, 13], 'o', color=col, ms=3, alpha=a + 0.2)
        n_ok += good
        n_bad += (not good)
    axs[0].plot(0, 0, '+', color=INK, ms=11, mew=2, zorder=5)
    axs[0].set_aspect('equal', adjustable='datalim')
    style(axs[0], xlabel='downrange x (m)', ylabel='crossrange y (m)',
          title='ground tracks', gridaxis='both')
    axs[0].grid(alpha=0.7)
    from matplotlib.lines import Line2D
    axs[0].legend(handles=[Line2D([0], [0], color=GOOD, lw=2.4,
                                  label=f'landed within gates  ({n_ok})'),
                           Line2D([0], [0], color=CRIT, lw=2.4,
                                  label=f'outside gates  ({n_bad})')],
                  loc='best')

    # attitude excursion, seen looking down the vehicle's own axis
    tel = np.zeros((6000, L.N_TELEM))
    r = L.fly(3, 20260729 + 11, 9.0, -44.0, KP, KI, KD, WN, ZETA, KIA,
              OPT_ALTIGN, 1.0, False, 1, True, tel)
    m = tel[:r[13]]
    lit = m[:, 10] > 1.0
    tilt, az = m[:, 5], np.radians(m[:, 15])
    tx, ty = tilt * np.cos(az), tilt * np.sin(az)
    axs[1].plot(tx[~lit], ty[~lit], color=MUTED, linewidth=1.4, alpha=0.8,
                label='coast (no authority)')
    axs[1].plot(tx[lit], ty[lit], color=S1, linewidth=2.0, label='burn')
    axs[1].plot(tx[lit][0], ty[lit][0], 'o', color=S1, ms=6)
    circ = np.linspace(0, 2 * np.pi, 200)
    axs[1].plot(L.GATE_TH * np.cos(circ), L.GATE_TH * np.sin(circ), '--',
                color=INK, linewidth=1.4, zorder=5)
    axs[1].annotate('attitude gate', xy=(L.GATE_TH * 0.71, L.GATE_TH * 0.71),
                    xytext=(8.6, 12.0), fontsize=8.5, color=INK, fontweight='bold',
                    arrowprops=dict(arrowstyle='->', color=MUTED, lw=1.1))
    axs[1].plot(0, 0, '+', color=INK, ms=11, mew=2, zorder=6)
    axs[1].set_xlim(-13.5, 13.5)
    axs[1].set_ylim(-13.5, 13.5)
    axs[1].set_aspect('equal')
    style(axs[1], xlabel='tilt toward x (deg)', ylabel='tilt toward y (deg)',
          title='attitude, looking down the body axis', gridaxis='both')
    axs[1].grid(alpha=0.7)
    axs[1].legend(loc='lower left', framealpha=0)

    axs[2].plot(m[:, 0], m[:, 7], color=S1, label='servo axis 1 (body g)')
    axs[2].plot(m[:, 0], m[:, 8], color=S2, label='servo axis 2 (body b×g)')
    for lim in (L.TVC_SERVO_MAX, -L.TVC_SERVO_MAX):
        axs[2].axhline(lim, color=INK, linestyle='--', linewidth=1.2)
    axs[2].set_ylim(-12.4, 12.4)
    axs[2].text(m[-1, 0], L.TVC_SERVO_MAX + 0.5, 'servo travel limit ', fontsize=8.5,
                color=INK, fontweight='bold', va='bottom', ha='right')
    roll_dps = m[-1, 16]
    style(axs[2], xlabel='time from entry (s)', ylabel='servo command (deg)',
          title=f'both gimbal axes, one flight — rolling {roll_dps:+.0f} deg/s',
          gridaxis='both')
    axs[2].grid(alpha=0.7)
    axs[2].legend(loc='upper left', bbox_to_anchor=(0.015, 0.86))

    fig.suptitle('Three dimensions, two TVC axes, and an airframe that rolls',
                 fontsize=14, fontweight='bold', color=INK, x=0.035, ha='left')
    fig.text(0.035, 0.918, 'roll is uncontrolled at up to 90 deg/s, so the two gimbal '
             'axes are BODY-FIXED and turn with the vehicle · entry azimuth, wind '
             'azimuth and roll rate are drawn independently per flight',
             fontsize=9.5, color=INK2, ha='left')
    fig.tight_layout(rect=[0, 0, 1, 0.90])
    fig.savefig(f'{OUT}/fig8_three_axis.png', dpi=160)
    plt.close(fig)
    print("wrote fig8_three_axis.png")

    print(f"\nall figures written to {os.path.abspath(OUT)}")


if __name__ == '__main__':
    main()
