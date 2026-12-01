import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.cm as cm
import matplotlib.colors as mcolors
from mpl_toolkits.mplot3d import Axes3D
from pathlib import Path

# Artificial vector field (collision scoring of the wedge), see avf.py
try:
    from avf import AVFParams, rotate_twists, score_wedge_collision
except ImportError:
    from gripper.avf import AVFParams, rotate_twists, score_wedge_collision

def net_air_pressure(air_pressures):
    """
    This method takes the pressure readings, assigns them to the air-pressure unit vector and
    obtaind the net_air_pressure vy vector addition
    """

    # Suction-Cup angular location
    scA_loc = + np.pi/3
    scB_loc = + np.pi
    scC_loc = - np.pi/3

    # Air-pressure Unit Vectors
    uA = np.array([np.cos(scA_loc), np.sin(scA_loc), 0])
    uB = np.array([np.cos(scB_loc), np.sin(scB_loc), 0])
    uC = np.array([np.cos(scC_loc), np.sin(scC_loc), 0])

    # Air-pressure vectors
    vA = air_pressures[0] * uA
    vB = air_pressures[1] * uB
    vC = air_pressures[2] * uC

    vSum = vA + vB + vC

    return vSum



def axis_of_rotation(sum_vector):
    """
    The function returns a unit vector that represents an axis of rotation perpendicular
    to the given vector v_sum. This is often used in applications involving rotations, 
    such as robotics or computer graphics, where you need to define a rotation around a specific axis.
    """

    # Approach 1 from Olivias
    # omega = np.array([1., 1., 0. ])
    # omega -= omega.dot(sum_vector) * sum_vector / np.linalg.norm(sum_vector)**2
    # omega /= np.linalg.norm(omega)   #gripper frame

    # Approach 2 from Alejo
    theta = np.arctan2(sum_vector[1], sum_vector[0])

    theta -= np.pi/2          # rotate -90deg

    return theta

def wedge_of_axes(air_pressures, d_theta = 1, wedge_angle = 60, gripper_height = 0.19,
                  engage_threshold = 400):
    """
    This function optains the wedge of possible axis to rotate the gipper which will rotate towards engaging 
    at least one more suction cup. 

    The width of the wedge is determined by the number of suction cups engaged. For starters this will be a 
    margin around the best axis of rotation, however it could also be the biaxis between two suction cups if 
    only one is engaged, or the axis at one suction if two are engaged. We will provide a wedge of plus or 
    minus 60 degrees for when one suction cup is engaged, and a wedge of plus or minus 30 degrees when two 
    suction cups are engaged. 

    Parameters
    ----------
    air_pressures : list
        A list containing the air pressure readings from the suction cups.
    d_theta : float
        Angular spacing between consecutive axes in the wedge [deg].
    wedge_angle : float
        The total angle of the wedge [deg].
    gripper_height : float
        Distance from 'tool0' to the plane of the suction cups [m] (GRIPPER_HEIGHT in grasp_controller).
    engage_threshold : float
        A cup is engaged when its pressure is below this [hPa] (ENGAGEMENT_THRESHOLD in
        grasp_controller). Also passed to center_of_rotation() so the pivot uses the same cups.


    Returns
    -------
    wedge : numpy array
        A 2D array containing a descrete wedge of unit twists.
        Shape (N, 6): rows [vx, vy, vz, wx, wy, wz] = [v; w], the twist of 'tool0' for a rotation of
        1 rad/s about each candidate axis through the center of rotation (same pivot as
        center_of_rotation). Components are expressed in the 'gripper_scups_link' axes, so rotate both
        v and w into the Jacobian's frame before use. Ordered from -half_width to +half_width, so the
        best axis is the middle row. Shape (0, 6) when zero or all three suction cups are engaged
        (no wedge defined).

    """
    #get best rotation axis
    vsum = net_air_pressure(air_pressures)
    axis = axis_of_rotation(vsum)

    # Wedge margin
    n_engaged = sum(p < engage_threshold for p in air_pressures)
    if n_engaged == 1:
        half_width = np.radians(wedge_angle)
    elif n_engaged == 2:
        half_width = np.radians(wedge_angle / 2)
    else:
        return np.empty((0, 6))

    # Discretize the wedge of axes
    n_axes = int(round(2 * half_width / np.radians(d_theta))) + 1
    angles = axis + np.linspace(-half_width, half_width, n_axes)

    # Unit angular velocities
    w = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(n_axes)))

    # Linear velocity so the center of rotation stays fixed
    cr_x, cr_y = center_of_rotation(air_pressures, engage_threshold=engage_threshold)
    position_vector = np.array([-cr_x, -cr_y, -gripper_height])
    v = np.cross(w, position_vector)

    wedge = np.hstack((v, w))

    return wedge

def weight_wedge_pressure(air_pressures, wedge, weight_type = 'linear', scale = None):
    """
    This function weights the wedge of possible axes by the best axis of rotation to engage the remaining
    suction cups.

    Parameters
    ----------
    air_pressures : list
        A list containing the air pressure readings from the suction cups.
    wedge : numpy array
        An array containing the descretized wedge of unit twists [Nx6].
    weight_type : str
        'linear'   : w = max(0, 1 - |d| / scale)        (tent, like -abs())
        'gaussian' : w = exp(-d^2 / (2 * scale^2))      (scale = standard deviation)
        'laplace'  : w = exp(-|d| / scale)              (scale = diversity b)
        where d is the angle between each axis and the best axis.
    scale : float or None
        Spread of the weighting [deg]. If None it is taken from the wedge half-width: linear reaches 0 at
        the wedge edges, gaussian and laplace use half-width / 2 (both give exp(-2) ~ 0.14 at the edges).

    Returns
    -------
    weights : numpy array
        A 1D array contatining the weights for each axis in the wedge.
        Unit weights in [0, 1], equal to 1 at the best axis, so a gain can be applied later.
        Empty when the wedge is empty.
    """
    if len(wedge) == 0:
        return np.empty(0)

    # Best axis of rotation
    vsum = net_air_pressure(air_pressures)
    axis = axis_of_rotation(vsum)

    # Angle of each axis in the wedge from the best axis, wrapped to [-pi, pi)
    angles = np.arctan2(wedge[:, 4], wedge[:, 3])
    d = np.abs((angles - axis + np.pi) % (2 * np.pi) - np.pi)

    # Spread of the weighting
    half_width = np.max(d)
    if scale is None:
        scale = half_width if weight_type == 'linear' else half_width / 2
    else:
        scale = np.radians(scale)

    if weight_type == 'linear':
        weights = np.clip(1 - d / scale, 0, 1)
    elif weight_type == 'gaussian':
        weights = np.exp(-d**2 / (2 * scale**2))
    elif weight_type == 'laplace':
        weights = np.exp(-d / scale)
    else:
        raise ValueError(f"weight_type must be 'linear', 'gaussian' or 'laplace', got '{weight_type}'")

    return weights


def axis_angle_rotation(air_pressures, engage_threshold = 400):
    """This method obtains an axis-angle representation from the three air-pressure readings
    engage_threshold: a cup is engaged below this pressure [hPa]
    returns:    rotation_axis (rads)

    """

    LOWEST_VACUUM = 223         # Reference Vacuum [hPa]
    ENGAGE_THRESHOLD = engage_threshold      # Engagement reference [HPa]

    # Obtain addition vector    
    # air_pressures = [air_press_A, air_press_B, air_press_C]
    vsum = net_air_pressure(air_pressures)

    rotation_magnitude = np.linalg.norm(vsum)         # Norm of the vector
    rotation_axis = axis_of_rotation(vsum)
    
    # If all engaged, no need to rotate 
    if air_pressures[0] < ENGAGE_THRESHOLD and air_pressures[1] < ENGAGE_THRESHOLD and air_pressures[2] < ENGAGE_THRESHOLD:
        print('All 3 suction cups are engaged')
        rotation_magnitude = 0
        rotation_axis = 0

    return rotation_axis, rotation_magnitude


def center_of_rotation(air_pressures, engage_threshold = 400):
    """
    Method to translate the center of rotation to the intersection between (i) the line that connects
    the suction cups engaged and (ii) a line aligned with vsum.
    engage_threshold: a cup is engaged below this pressure [hPa]
    """
    pA = air_pressures[0]
    pB = air_pressures[1]
    pC = air_pressures[2]

    ENGAGE_THRESHOLD = engage_threshold
    SCUP_DISTANCE_TO_CENTER = 0.032     # [m] Distance from the center of the gripper to the center of the cup
    
    x = 0
    y = 0

    # Case A
    if pA < ENGAGE_THRESHOLD and pB > ENGAGE_THRESHOLD and pC > ENGAGE_THRESHOLD:
        x = np.cos(np.pi / 3) * SCUP_DISTANCE_TO_CENTER
        y = np.sin(np.pi / 3) * SCUP_DISTANCE_TO_CENTER
    
    # Case B
    if pB < ENGAGE_THRESHOLD and pA > ENGAGE_THRESHOLD and pC > ENGAGE_THRESHOLD:
        x = -SCUP_DISTANCE_TO_CENTER
        y = 0
    # Case C
    if pC < ENGAGE_THRESHOLD and pB > ENGAGE_THRESHOLD and pA > ENGAGE_THRESHOLD:
        x = np.cos(-np.pi / 3) * SCUP_DISTANCE_TO_CENTER
        y = np.sin(-np.pi / 3) * SCUP_DISTANCE_TO_CENTER
    
    
    # Case A & B
    if pA < ENGAGE_THRESHOLD and pB < ENGAGE_THRESHOLD and pC > ENGAGE_THRESHOLD:
        x = (1 / 2) * ((pA + pC - (2 * pB)) / (pA - (2 * pC) + pB)) * SCUP_DISTANCE_TO_CENTER
        y = (np.sqrt(3) / 2) * ((pA - pC) / (pA - (2 * pC) + pB)) * SCUP_DISTANCE_TO_CENTER
    # Case A & C
    if pA < ENGAGE_THRESHOLD and pC < ENGAGE_THRESHOLD and pB > ENGAGE_THRESHOLD:
        x = (1 / 2) * SCUP_DISTANCE_TO_CENTER
        y = (np.sqrt(3) / 2) * ((pA - pC) / (pA + pC - (2 * pB))) * SCUP_DISTANCE_TO_CENTER
    # Case B & C
    if pB < ENGAGE_THRESHOLD and pC < ENGAGE_THRESHOLD and pA > ENGAGE_THRESHOLD:
        x = (-1 / 2) * ((pA + pC - (2 * pB)) / ((2 * pA) - pC - pB)) * SCUP_DISTANCE_TO_CENTER
        y = (-np.sqrt(3) / 2) * ((pA - pC) / ((2 * pA) - pC - pB)) * SCUP_DISTANCE_TO_CENTER


    return round(x, 4), round(y, 4)     # Units in [m]

def score_wedge_by_manipulability(wedge: np.ndarray,
    q: np.ndarray,
    R_gripper_to_jacobian: np.ndarray,
    manipulability_threshold: float = 0.04,
    condition_threshold: float = 20.0,
    save_ellipse_plot: bool = True,
    ellipse_save_path: str | Path = "manipulability_ellipse.png",
    ellipse_scale: float = 0.3,
    dpi: int = 150,
) -> np.ndarray:
    """
    Score each candidate twist in *wedge* by how well the UR5e can execute it
    at joint configuration *q*, returning a [0, 1]-normalised weight per row.
 
    Parameters
    wedge : (N, 6) or (0, 6) ndarray
 
    q : (6,) ndarray
        Current UR5e joint angles in radians:
        [shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3].
 
    R_gripper_to_jacobian : (3, 3) ndarray
        Rotation matrix from gripper_scups_link into the Jacobian (base) frame.
        Applied to both the v and w components of each twist before scoring.
    
    manipulability_threshold : float, optional
        Minimum acceptable Yoshikawa manipulability w = prod(sigma).
        If w < threshold all weights are zeroed.  Default 0.04.
        A well-conditioned UR5e mid-workspace has w ≈ 0.08–0.15; values
        below ~0.04 indicate proximity to a singularity.
 
    condition_threshold : float, optional
        Maximum acceptable condition number sigma_max / sigma_min of Jv.
        If cond > threshold all weights are zeroed.  Default 20.0.
        Complements the Yoshikawa measure: a high condition number means
        the ellipsoid is very elongated even if its volume is non-zero.
 
    save_ellipse_plot : bool
        If True, compute the manipulability ellipse and save a figure to
        *ellipse_save_path*.  Default False.
 
    ellipse_save_path : str or Path
        Output path for the ellipse figure (png / pdf / svg).
        Only used when save_ellipse_plot is True.
 
    ellipse_scale : float, optional
        Visual scale factor for the ellipsoid size in the plot.
 
    dpi : int, optional
        Figure resolution.  Only used when save_ellipse_plot is True.
    """
    wedge = np.asarray(wedge, dtype=np.float64)
    if wedge.shape[0] == 0:
        return np.empty(0, dtype=np.float64)
    if wedge.ndim != 2 or wedge.shape[1] != 6:
        raise ValueError(f"wedge must be (N, 6), got {wedge.shape}")
 
    q = np.asarray(q, dtype=np.float64).ravel()
    if q.shape != (6,):
        raise ValueError(f"q must be (6,), got {q.shape}")
 
    R = np.asarray(R_gripper_to_jacobian, dtype=np.float64)
    if R.shape != (3, 3):
        raise ValueError(f"R_gripper_to_jacobian must be (3, 3), got {R.shape}")

    # UR5e Modified-DH parameters: [alpha_{i-1}, a_{i-1}, d_i, theta_off]
    DH = np.array([
        [0.0,          0.0,       0.1625,  0.0],
        [np.pi / 2,    0.0,       0.0,     0.0],
        [0.0,         -0.4250,    0.0,     0.0],
        [0.0,         -0.3922,    0.1333,  0.0],
        [np.pi / 2,    0.0,       0.0997,  0.0],
        [-np.pi / 2,   0.0,       0.0996,  0.0],
    ], dtype=np.float64)
 
    # Forward kinematics → joint frames
    T = np.eye(4, dtype=np.float64)
    frames = []
    for (alpha, a, d, t_off), qi in zip(DH, q):
        ct, st = np.cos(qi + t_off), np.sin(qi + t_off)
        ca, sa = np.cos(alpha),      np.sin(alpha)
        T = T @ np.array([
            [ct,       -st,       0.0,  a      ],
            [st * ca,   ct * ca, -sa,  -sa * d ],
            [st * sa,   ct * sa,  ca,   ca * d ],
            [0.0,       0.0,      0.0,  1.0    ],
        ], dtype=np.float64)
        frames.append(T.copy())
 
    # Geometric Jacobian in the base frame  J = [Jv; Jw]  shape (6, 6)
    p_ee = frames[-1][:3, 3]
    J    = np.zeros((6, 6), dtype=np.float64)
    for i in range(6):
        z_i = frames[i - 1][:3, 2] if i > 0 else np.array([0.0, 0.0, 1.0])
        p_i = frames[i - 1][:3, 3] if i > 0 else np.zeros(3)
        J[:3, i] = np.cross(z_i, p_ee - p_i)
        J[3:, i] = z_i
 
    # Rotate all twists from gripper frame into the Jacobian frame at once.
    # A twist [v; w] transforms as block_diag(R, R) @ [v; w].
    R6 = np.zeros((6, 6), dtype=np.float64)
    R6[:3, :3] = R
    R6[3:, 3:] = R
    wedge_base = (R6 @ wedge.T).T                                   # (N, 6)
 
    # Directional manipulability:  score_i = ‖ J^T t̂_i ‖
    norms      = np.linalg.norm(wedge_base, axis=1, keepdims=True)
    norms      = np.where(norms < 1e-12, 1.0, norms)
    wedge_unit = wedge_base / norms                                  # (N, 6)
 
    raw_scores = np.linalg.norm(J.T @ wedge_unit.T, axis=0)         # (N,)
 
    s_min, s_max = raw_scores.min(), raw_scores.max()
    span = s_max - s_min
    weights = (
        np.ones(wedge.shape[0], dtype=np.float64) if span < 1e-12
        else (raw_scores - s_min) / span
    )

    # checking if it is well-conditioned
    U, sigma, _ = np.linalg.svd(J[:3, :], full_matrices=False)
    w    = float(np.prod(sigma))
    cond = sigma[0] / sigma[-1] if sigma[-1] > 1e-10 else np.inf
 
    if w < manipulability_threshold or cond > condition_threshold:
        print(
            f"[score_wedge_by_manipulability] ill-conditioned: "
            f"w={w:.4f} (min {manipulability_threshold}), "
            f"cond={cond:.2f} (max {condition_threshold}) — returning zero weights."
        )
        weights = np.zeros(wedge.shape[0], dtype=np.float64)
 
    # plot and save the manipulability ellipse
    if save_ellipse_plot:
        U, sigma, _ = np.linalg.svd(J[:3, :], full_matrices=False)
        w    = float(np.prod(sigma))
        cond = sigma[0] / sigma[-1] if sigma[-1] > 1e-10 else np.inf
 
        # Ellipsoid surface mesh — unit sphere stretched by sigma_i * scale
        n = 50
        u_grid = np.linspace(0, 2 * np.pi, n)
        v_grid = np.linspace(0, np.pi, n)
        sphere = np.vstack([
            np.outer(np.cos(u_grid), np.sin(v_grid)).ravel(),
            np.outer(np.sin(u_grid), np.sin(v_grid)).ravel(),
            np.outer(np.ones_like(u_grid), np.cos(v_grid)).ravel(),
        ])
        pts = (U * (sigma * ellipse_scale)) @ sphere + p_ee[:, np.newaxis]
        X = pts[0].reshape(n, n)
        Y = pts[1].reshape(n, n)
        Z = pts[2].reshape(n, n)
 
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
            ax.quiver(*p_ee, *v_ax, color=colors_axes[i], linewidth=2.0,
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
            f"w = {w:.4f}    cond(Jv) = {cond:.2f}    "
            f"q = [{', '.join(f'{np.degrees(qi):.1f}°' for qi in q)}]",
            color="white", fontsize=9, pad=10,
        )
        ax.legend(fontsize=8, loc="upper left",
                  facecolor="#1a1a1a", edgecolor="#444444", labelcolor="white",
                  framealpha=0.8)
 
        plt.tight_layout()
 
        save_path = Path(ellipse_save_path)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(save_path, dpi=dpi, bbox_inches="tight",
                    facecolor=fig.get_facecolor())
        plt.close(fig)
        print(f"[score_wedge_by_manipulability] ellipse saved → {save_path.resolve()}")
 
    return weights


def weight_wedge_collision(wedge, R_wedge, points, point_maps, obstacles, point_radii=None,
                           d_safe=0.02, step=np.radians(5.0), n_substeps=3,
                           length_scale=0.03, ignore_names=()):
    """
    Collision weight for each axis in the wedge (artificial vector field part).

    Each candidate twist is stepped forward a small amount (`step` rad of rotation) and the
    smallest gap between the control points (gripper, wrist, arm links) and the trellis is
    found. The weight is 1 when clear and drops exponentially to 0 at d_safe:
        weight = 1 - exp(-(gap - d_safe) / length_scale),   0 if gap <= d_safe

    Parameters
    ----------
    wedge : numpy array
        (N, 6) unit twists from wedge_of_axes(), in 'gripper_scups_link' axes.
    R_wedge : 3x3 array or scipy Rotation
        Rotation from 'gripper_scups_link' to the planning frame.
    points, point_maps, point_radii :
        Control points in the planning frame and their 3x6 twist->velocity maps
        (see avf_scene.AVFScene.context()).
    obstacles : list of avf.Cylinder
        Trellis / tree-template primitives in the planning frame.

    Returns
    -------
    score : avf.WedgeCollisionScore
        .weights (N,) in [0, 1], same row order as the wedge, plus .min_gap, .feasible,
        .cost and .closest_point for debugging.
    """
    params = AVFParams(d_safe=d_safe, ignore_names=list(ignore_names))
    return score_wedge_collision(rotate_twists(wedge, R_wedge), points, point_maps, obstacles,
                                 params, point_radii, step, n_substeps, length_scale)


def choose_wedge_twist(wedge, weights, gains=None, speed=1.0, min_score=0.05):
    """
    Select the twist to command from the weighted wedge of axes.

    The weights are combined as a product with the gains as exponents:
        score = prod_i( w_i ** gain_i )
    This allows for manipulabiltiy or collisions to completely disreguard a direction. 

    Parameters
    ----------
    wedge : numpy array
        (N, 6) unit twists from wedge_of_axes() (||w|| = 1 per row).
    weights : dict
        name -> (N,) weights in [0, 1], same row order as the wedge
        (e.g. 'pressure', 'collision', 'manipulability'). Values are clipped to [0, 1].
    gains : dict or None
        name -> exponent for that weight. Missing names default to 1.
    speed : float
        Scale applied to the chosen unit twist [rad/s], e.g. KP * ||vSum||.
    min_score : float
        If the best score is below this, no twist is returned (stop / close the gripper).

    Returns
    -------
    twist : numpy array or None
        (6,) [v; w] = speed * best row, in the wedge's frame. None if the wedge is empty or the
        best score is below min_score.
    index : int or None
        Row of the wedge that was chosen (None when nothing was chosen).
    score : numpy array
        (N,) combined score of every axis, for logging / debugging.
    """
    wedge = np.asarray(wedge, dtype=np.float64)
    n = wedge.shape[0] if wedge.size else 0
    if n == 0:
        return None, None, np.empty(0)

    gains = gains or {}
    score = np.ones(n)
    for name, w in weights.items():
        w = np.clip(np.asarray(w, dtype=np.float64), 0.0, 1.0)
        if w.shape != (n,):
            raise ValueError(f"weights['{name}'] must have shape ({n},), got {w.shape}")
        score *= w ** gains.get(name, 1.0)

    best = int(np.argmax(score))
    if score[best] < min_score:
        return None, None, score
    return speed * wedge[best], best, score


def main():
    pass

if __name__ == '__main__':
    main()