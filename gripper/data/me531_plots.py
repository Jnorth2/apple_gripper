import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.cm as cm
import matplotlib.colors as mcolors
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
from pathlib import Path
import csv
 
 
def plot_manipulability_ellipse(
    J: np.ndarray,
    p_ee: np.ndarray,
    save_path: str | Path = "manipulability_ellipse.png",
    ellipse_scale: float = 0.3,
    dpi: int = 150,
) -> Path:
    """
    Plot the manipulability ellipse of the UR5e and save the figure to disk.
 
    All kinematics are assumed to have been computed already by the caller
    (e.g. inside score_wedge_by_manipulability).  Pass the Jacobian and
    end-effector position directly to avoid recomputing them.
 
    Parameters
    ----------
    J : (6, 6) ndarray
        Geometric Jacobian in the base frame, layout [Jv; Jw].
        The linear sub-block Jv = J[:3, :] is used for the ellipse.
 
    p_ee : (3,) ndarray
        End-effector position in the base frame [m].
        Used as the centre of the ellipsoid.
 
    save_path : str or Path, optional
        Output file path (png / pdf / svg).  Default "manipulability_ellipse.png".
 
    ellipse_scale : float, optional
        Visual scale factor for the ellipsoid size.
 
    dpi : int, optional
        Figure resolution.
 
    Returns
    -------
    Absolute Path of the saved file.
    """
    J    = np.asarray(J,    dtype=np.float64)
    p_ee = np.asarray(p_ee, dtype=np.float64).ravel()
 
    # ------------------------------------------------------------------
    # SVD of linear sub-Jacobian
    # ------------------------------------------------------------------
    U, sigma, _ = np.linalg.svd(J[:3, :], full_matrices=False)
    w    = float(np.prod(sigma))
    cond = sigma[0] / sigma[-1] if sigma[-1] > 1e-10 else np.inf
 
    # ------------------------------------------------------------------
    # Ellipsoid surface mesh
    # ------------------------------------------------------------------
    n = 50
    u = np.linspace(0, 2 * np.pi, n)
    v = np.linspace(0, np.pi, n)
    sphere = np.vstack([
        np.outer(np.cos(u), np.sin(v)).ravel(),
        np.outer(np.sin(u), np.sin(v)).ravel(),
        np.outer(np.ones_like(u), np.cos(v)).ravel(),
    ])
    pts = (U * (sigma * ellipse_scale)) @ sphere + p_ee[:, np.newaxis]
    X = pts[0].reshape(n, n)
    Y = pts[1].reshape(n, n)
    Z = pts[2].reshape(n, n)
 
    # ------------------------------------------------------------------
    # Plot
    # ------------------------------------------------------------------
    fig = plt.figure(figsize=(8, 7), facecolor="#0f0f0f")
    ax  = fig.add_subplot(1, 1, 1, projection="3d")
    ax.set_facecolor("#0f0f0f")
 
    norm_z = mcolors.Normalize(vmin=Z.min(), vmax=Z.max())
    ax.plot_surface(X, Y, Z, facecolors=cm.cool(norm_z(Z)),
                    alpha=0.4, linewidth=0, antialiased=True)
    ax.plot_wireframe(X, Y, Z, color="#44aacc", linewidth=0.25, alpha=0.2)
 
    colors_axes = ["#ff4444", "#44ff88", "#4488ff"]
    for i in range(3):
        v_ax = U[:, i] * sigma[i] * ellipse_scale
        ax.quiver(*p_ee, *v_ax,  color=colors_axes[i], linewidth=2.0,
                  arrow_length_ratio=0.12,
                  label=f"σ{['₁','₂','₃'][i]} = {sigma[i]:.3f}")
        ax.quiver(*p_ee, *(-v_ax), color=colors_axes[i], linewidth=2.0,
                  arrow_length_ratio=0.0, alpha=0.45)
 
    ax.scatter(*p_ee, color="white", s=50, zorder=10)
 
    for pane in [ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane]:
        pane.fill = False
        pane.set_edgecolor("#2a2a2a")
    ax.tick_params(colors="#777777", labelsize=7)
    ax.set_xlabel("X (m)", color="#888888", fontsize=8, labelpad=4)
    ax.set_ylabel("Y (m)", color="#888888", fontsize=8, labelpad=4)
    ax.set_zlabel("Z (m)", color="#888888", fontsize=8, labelpad=4)
    ax.set_title(
        f"Manipulability ellipse — UR5e\n"
        f"w = {w:.4f}    cond(Jv) = {cond:.2f}",
        color="white", fontsize=9, pad=10,
    )
    ax.legend(fontsize=8, loc="upper left",
              facecolor="#1a1a1a", edgecolor="#444444", labelcolor="white",
              framealpha=0.8)
 
    plt.tight_layout()
 
    save_path = Path(save_path)
    save_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(save_path, dpi=dpi, bbox_inches="tight",
                facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"[plot_manipulability_ellipse] saved → {save_path.resolve()}")
    return save_path.resolve()
 
 
def plot_ellipses_from_csv(
    csv_path: str | Path,
    output_dir: str | Path = "ellipse_plots",
    ellipse_scale: float = 0.3,
    dpi: int = 150,
) -> list[Path]:
    """
    Read a CSV file produced by score_wedge_by_manipulability and generate
    one manipulability ellipse plot per row, saving each to *output_dir*.
 
    Parameters
    ----------
    csv_path : str or Path
        Path to the CSV file written by score_wedge_by_manipulability.
        Expected columns:
            call_index, p_ee_x, p_ee_y, p_ee_z, J_00 … J_55
 
    output_dir : str or Path, optional
        Directory to save the plots into.  Created if it does not exist.
        Each file is named  ellipse_<call_index>.png.
 
    ellipse_scale : float, optional
        Visual scale factor passed to plot_manipulability_ellipse.
 
    dpi : int, optional
        Figure resolution passed to plot_manipulability_ellipse.
 
    Returns
    -------
    saved_paths : list of Path
        Absolute paths of every file written, in row order.
 
    """
 
    csv_path  = Path(csv_path)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
 
    saved_paths = []
 
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            call_index = int(row["call_index"])
 
            # --- reconstruct p_ee (3,) ----------------------------------------
            p_ee = np.array([
                float(row["p_ee_x"]),
                float(row["p_ee_y"]),
                float(row["p_ee_z"]),
            ], dtype=np.float64)
 
            # --- reconstruct J (6, 6) row-major --------------------------------
            J = np.array(
                [float(row[f"J_{r}{c}"]) for r in range(6) for c in range(6)],
                dtype=np.float64,
            ).reshape(6, 6)
 
            # --- plot ----------------------------------------------------------
            save_path = output_dir / f"ellipse_{call_index:04d}.png"
            plot_manipulability_ellipse(
                J             = J,
                p_ee          = p_ee,
                save_path     = save_path,
                ellipse_scale = ellipse_scale,
                dpi           = dpi,
            )
            saved_paths.append(save_path.resolve())
 
    print(f"[plot_ellipses_from_csv] wrote {len(saved_paths)} plots to {output_dir.resolve()}")
    return saved_paths