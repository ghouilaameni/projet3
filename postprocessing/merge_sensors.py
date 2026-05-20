import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation as R
from filterpy.kalman import UnscentedKalmanFilter, MerweScaledSigmaPoints
import plotly.graph_objects as go
from scipy.signal import savgol_filter
from filterpy.kalman import ExtendedKalmanFilter

from utils.data_utils import get_sensor_data, project_geodetic_to_enu

def compute_jacobian_F(state, dt, u, fx_func):
    """
    Computes the Jacobian matrix (F) of the non-linear state transition 
    function using central finite differences.
    """
    eps = 1e-5
    F = np.zeros((9, 9))
    
    for i in range(9):
        state_plus = state.copy()
        state_plus[i] += eps
        state_minus = state.copy()
        state_minus[i] -= eps
        
        f_plus = fx_func(state_plus, dt, u)
        f_minus = fx_func(state_minus, dt, u)
        
        diff = f_plus - f_minus
        
        # Ensure angular differences wrap correctly [-pi, pi] to prevent massive derivative spikes
        for j in [6, 7, 8]:
            diff[j] = normalize_angle(diff[j])
            
        F[:, i] = diff / (2 * eps)
        
    return F

def merge_sensors_ekf(synced_gps_data, imu_data, hx, fx, dt, init_yaw =0.0):
    dim_x = 9
    dim_z = 3

    # Initialize the Extended Kalman Filter
    ekf = ExtendedKalmanFilter(dim_x=dim_x, dim_z=dim_z)

    # ---------------------------------------------------------
    # Initial state setup
    # ---------------------------------------------------------
    first_imu = imu_data.iloc[0]
    ax0 = first_imu['accel_x_g'] * 9.80665
    ay0 = first_imu['accel_y_g'] * 9.80665
    az0 = first_imu['accel_z_g'] * 9.80665
    
    init_roll = np.arctan2(ay0, az0)
    init_pitch = np.arctan2(-ax0, np.sqrt(ay0**2 + az0**2))

    
    ekf.x = np.array([0., 0., 0., 0., 0., 0., init_roll, init_pitch, init_yaw])
    ekf.P = np.diag([5.0, 5.0, 5.0, 1.0, 1.0, 1.0, 0.5, 0.5, 0.5]) ** 2

    # ---------------------------------------------------------
    # Hardcoded Standard Deviations
    # ---------------------------------------------------------
    std_ax = 0.23829836782116545
    std_ay = 0.10083849265258597
    std_az = 0.14935521471695387
    
    std_wx = 0.0009033103038896362
    std_wy = 0.009871855095840803
    std_wz = 0.005247975255231511
    
    std_gps_x = 0.31866192636365853
    std_gps_y = 0.29660521335606005
    std_gps_z = 0.22499545012126337

    # ---------------------------------------------------------
    # Matrices Definition (Q, R)
    # ---------------------------------------------------------
    q_pos_x = 0.5 * std_ax * (dt ** 2)
    q_pos_y = 0.5 * std_ay * (dt ** 2)
    q_pos_z = 0.5 * std_az * (dt ** 2)
    
    q_vel_x = std_ax * dt
    q_vel_y = std_ay * dt
    q_vel_z = std_az * dt
    
    q_rot_roll = std_wx * dt
    q_rot_pitch = std_wy * dt
    q_rot_yaw = std_wz * dt
    
    ekf.Q = np.diag([
        q_pos_x, q_pos_y, q_pos_z, 
        q_vel_x, q_vel_y, q_vel_z, 
        q_rot_roll, q_rot_pitch, q_rot_yaw
    ]) ** 2

    ekf.R = np.diag([
        std_gps_x ** 2, 
        std_gps_y ** 2, 
        std_gps_z ** 2
    ])

    # ---------------------------------------------------------
    # Measurement Jacobian Helper
    # ---------------------------------------------------------
    def H_jacobian(x):
        """
        Returns the Jacobian of the measurement function.
        Since hx(x) is just [x[0], x[1], x[2]], the derivative is a constant matrix.
        """
        H = np.zeros((3, 9))
        H[0, 0] = 1.0
        H[1, 1] = 1.0
        H[2, 2] = 1.0
        return H

    filtered_states = []

    for i in range(len(imu_data)):
        imu_row = imu_data.iloc[i]
        gps_row = synced_gps_data.iloc[i]

        ax = imu_row['accel_x_g'] * 9.80665
        ay = imu_row['accel_y_g'] * 9.80665
        az = imu_row['accel_z_g'] * 9.80665
        wx = np.deg2rad(imu_row['gyro_x_dps'])
        wy = np.deg2rad(imu_row['gyro_y_dps'])
        wz = np.deg2rad(imu_row['gyro_z_dps'])

        imu_accel = [ax, ay, az, wx, wy, wz]

        # Symmetrize P to prevent numerical instability over time
        ekf.P = (ekf.P + ekf.P.T) / 2.0
        np.fill_diagonal(ekf.P, ekf.P.diagonal() + 1e-9)
        
        # ---------------------------------------------------------
        # 1. PREDICT STEP 
        # ---------------------------------------------------------
        F = compute_jacobian_F(ekf.x, dt, imu_accel, fx)
        x_pred = fx(ekf.x, dt, imu_accel)
        P_pred = F @ ekf.P @ F.T + ekf.Q
        
        ekf.x = x_pred
        ekf.P = P_pred
        
        for idx in [6, 7, 8]:
            ekf.x[idx] = normalize_angle(ekf.x[idx])

        # ---------------------------------------------------------
        # 2. UPDATE STEP 
        # ---------------------------------------------------------
        z = np.array([gps_row['x'], gps_row['y'], gps_row['z']])
        
        # FilterPy EKF requires the measurement function and its Jacobian
        ekf.update(z, HJacobian=H_jacobian, Hx=hx)
        
        for idx in [6, 7, 8]:
            ekf.x[idx] = normalize_angle(ekf.x[idx])

        filtered_states.append(ekf.x.copy())

    fused_filtered_data_df = pd.DataFrame(
        filtered_states,
        columns=['est_x', 'est_y', 'est_z', 'est_vx', 'est_vy', 'est_vz', 'est_roll', 'est_pitch', 'est_yaw']
    )
    return fused_filtered_data_df

def state_mean(sigmas, Wm):
    """
    Calcule la moyenne correcte pour un vecteur d'état à 9 dimensions.
    Les indices 0 à 5 sont linéaires, les indices 6, 7, 8 sont des angles (Roll, Pitch, Yaw).
    """
    x = np.zeros(9)
    
    for i in range(6):
        x[i] = np.sum(sigmas[:, i] * Wm)
        
    for i in [6, 7, 8]:
        sum_sin = np.sum(np.sin(sigmas[:, i]) * Wm)
        sum_cos = np.sum(np.cos(sigmas[:, i]) * Wm)
        x[i] = np.arctan2(sum_sin, sum_cos)
        
    return x

def residual_x(a, b):
    """
    Calcule la différence résiduelle entre deux vecteurs d'état à 9 dimensions
    en s'assurant que l'écart des angles (indices 6, 7, 8) reste dans [-pi, pi].
    """
    y = a - b
    
    for i in [6, 7, 8]:
        y[i] = (y[i] + np.pi) % (2 * np.pi) - np.pi
        
    return y

def normalize_angle(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi

def fx(state, dt, u):
    x, y, z, vx, vy, vz, roll, pitch, yaw = state
    ax, ay, az, wx, wy, wz = u

    # Keep angles wrapped inside fx as well
    new_roll = normalize_angle(roll + wx * dt)
    new_pitch = normalize_angle(pitch + wy * dt)
    new_yaw = normalize_angle(yaw + wz * dt)

    rot = R.from_euler('xyz', [roll, pitch, yaw], degrees=False)
    a_body = np.array([ax, ay, az])
    a_global = rot.apply(a_body)

    # SUBTRACT GRAVITY (Assuming ax, ay, az are now in m/s^2)
    gravity = 9.80665
    a_global[2] -= gravity

    new_vx = vx + a_global[0] * dt
    new_vy = vy + a_global[1] * dt
    new_vz = vz + a_global[2] * dt

    new_x = x + vx * dt + 0.5 * a_global[0] * dt**2
    new_y = y + vy * dt + 0.5 * a_global[1] * dt**2
    new_z = z + vz * dt + 0.5 * a_global[2] * dt**2

    return np.array([
        new_x, new_y, new_z,
        new_vx, new_vy, new_vz,
        new_roll, new_pitch, new_yaw
    ])

def hx(state):
    return np.array([state[0], state[1], state[2]])


def merge_sensors(synced_gps_data, imu_data, hx, fx, dt, init_yaw = 0.0, method = "ukf"):
    if method == "ukf":
        return merge_sensors_ukf(synced_gps_data, imu_data, hx, fx, dt, init_yaw)
    elif method == "ekf":
        return merge_sensors_ekf(synced_gps_data, imu_data, hx, fx, dt, init_yaw)
    else:
        raise ValueError("Invalid method. Choose 'ukf' or 'ekf'.")
    

def merge_sensors_ukf(synced_gps_data, imu_data, hx, fx, dt, init_yaw = 0.0):
    dim_x = 9
    dim_z = 3

    points = MerweScaledSigmaPoints(
        n=dim_x, alpha=1e-3, beta=2.0, kappa=0.0, subtract=residual_x
    )

    ukf = UnscentedKalmanFilter(
        dim_x=dim_x, dim_z=dim_z, dt=dt, fx=fx, hx=hx, points=points,
        x_mean_fn=state_mean, residual_x=residual_x
    )

    # Initial state setup
    first_imu = imu_data.iloc[0]
    ax0 = first_imu['accel_x_g'] * 9.80665
    ay0 = first_imu['accel_y_g'] * 9.80665
    az0 = first_imu['accel_z_g'] * 9.80665
    
    init_roll = np.arctan2(ay0, az0)
    init_pitch = np.arctan2(-ax0, np.sqrt(ay0**2 + az0**2))
    
    ukf.x = np.array([0., 0., 0., 0., 0., 0., init_roll, init_pitch, init_yaw])
    ukf.P = np.diag([5.0, 5.0, 5.0, 1.0, 1.0, 1.0, 0.5, 0.5, 0.5]) ** 2

    # ---------------------------------------------------------
    # Hardcoded Standard Deviations
    # ---------------------------------------------------------
    #{'gps_pos': [0.31866192636365853, 0.29660521335606005, 0.22499545012126337], 'imu_accel': [0.12050746108979685, 0.055438732491392494, 0.0804588145515322], 'imu_gyro': [0.0007488765435705445, 0.00798383134660802, 0.00388816565378455]}

    # IMU Accelerometer Noise (m/s^2)
    std_ax = 0.23829836782116545
    std_ay = 0.10083849265258597
    std_az = 0.14935521471695387
    
    # IMU Gyroscope Noise (rad/s)
    std_wx = 0.0009033103038896362
    std_wy = 0.009871855095840803
    std_wz = 0.005247975255231511
    
    # GPS Position Noise (meters)
    std_gps_x = 0.31866192636365853
    std_gps_y = 0.29660521335606005
    std_gps_z = 0.22499545012126337

    # ---------------------------------------------------------
    # Q Matrix (Process Noise)
    # ---------------------------------------------------------
    q_pos_x = 0.5 * std_ax * (dt ** 2)
    q_pos_y = 0.5 * std_ay * (dt ** 2)
    q_pos_z = 0.5 * std_az * (dt ** 2)
    
    q_vel_x = std_ax * dt
    q_vel_y = std_ay * dt
    q_vel_z = std_az * dt
    
    q_rot_roll = std_wx * dt
    q_rot_pitch = std_wy * dt
    q_rot_yaw = std_wz * dt
    
    ukf.Q = np.diag([
        q_pos_x, q_pos_y, q_pos_z, 
        q_vel_x, q_vel_y, q_vel_z, 
        q_rot_roll, q_rot_pitch, q_rot_yaw
    ]) ** 2

    # ---------------------------------------------------------
    # R Matrix (Measurement Noise)
    # ---------------------------------------------------------
    ukf.R = np.diag([
        std_gps_x ** 2, 
        std_gps_y ** 2, 
        std_gps_z ** 2
    ])

    filtered_states = []

    for i in range(len(imu_data)):
        imu_row = imu_data.iloc[i]
        gps_row = synced_gps_data.iloc[i]

        ax = imu_row['accel_x_g'] * 9.80665
        ay = imu_row['accel_y_g'] * 9.80665
        az = imu_row['accel_z_g'] * 9.80665
        wx = np.deg2rad(imu_row['gyro_x_dps'])
        wy = np.deg2rad(imu_row['gyro_y_dps'])
        wz = np.deg2rad(imu_row['gyro_z_dps'])

        imu_accel = [ax, ay, az, wx, wy, wz]

        ukf.P = (ukf.P + ukf.P.T) / 2.0
        np.fill_diagonal(ukf.P, ukf.P.diagonal() + 1e-9)
        
        ukf.predict(dt=dt, u=imu_accel)
        
        for idx in [6, 7, 8]:
            ukf.x[idx] = normalize_angle(ukf.x[idx])

        z = np.array([gps_row['x'], gps_row['y'], gps_row['z']])
        ukf.update(z)
        
        for idx in [6, 7, 8]:
            ukf.x[idx] = normalize_angle(ukf.x[idx])

        filtered_states.append(ukf.x.copy())

    fused_filtered_data_df = pd.DataFrame(
        filtered_states,
        columns=['est_x', 'est_y', 'est_z', 'est_vx', 'est_vy', 'est_vz', 'est_roll', 'est_pitch', 'est_yaw']
    )
    return fused_filtered_data_df

def smooth_trajectory(df, window_size=500, polyorder=2):
    """
    Applique un filtre de Savitzky-Golay pour lisser les micro-oscillations (jitter) 
    sans dégrader la géométrie des virages serrés.
    Génère de nouvelles colonnes 'x_smoothed' et 'y_smoothed'.
    """
    df = df.copy()

    savgol_window = window_size if window_size % 2 != 0 else window_size + 1
    
    df['x_smoothed'] = savgol_filter(df['est_x'], window_length=savgol_window, polyorder=polyorder)
    df['y_smoothed'] = savgol_filter(df['est_y'], window_length=savgol_window, polyorder=polyorder)
    df['z_smoothed'] = savgol_filter(df['est_z'], window_length=savgol_window, polyorder=polyorder)
    
    return df

def plot_interactive_3d_trajectory(df_final, gps_data):
    fig = go.Figure()

    # 1. Trajectoire estimée par l'UKF (Ligne Bleue)
    fig.add_trace(go.Scatter3d(
        x=df_final['est_x'],
        y=df_final['est_y'],
        z=df_final['est_z'],
        mode='lines',
        name='UKF Estimated Trajectory',
        line=dict(color='blue', width=4)
    ))

    # =====================================================================
    # NOUVELLE TRACE : Trajectoire lissée (Savitzky-Golay)
    # =====================================================================
    fig.add_trace(go.Scatter3d(
        x=df_final['x_smoothed'],
        y=df_final['y_smoothed'],
        z=df_final['z_smoothed'],
        mode='lines',
        name='Savitzky-Golay Smoothed',
        line=dict(color='green', width=10) 
    ))

    # 3. Mesures GPS bruitées (Points rouges)
    fig.add_trace(go.Scatter3d(
        x=gps_data['x'],
        y=gps_data['y'],
        z=gps_data['z'],
        mode='markers',
        name='Noisy GPS Measurements',
        marker=dict(color='red', size=4, symbol='cross'),
        opacity=0.4 
    ))

    # 4. Point de départ (Vert)
    fig.add_trace(go.Scatter3d(
        x=[df_final['est_x'].iloc[0]],
        y=[df_final['est_y'].iloc[0]],
        z=[df_final['est_z'].iloc[0]],
        mode='markers',
        name='Start',
        marker=dict(color='black', size=8, symbol='circle')
    ))

    # 5. Point d'arrivée (Violet)
    fig.add_trace(go.Scatter3d(
        x=[df_final['est_x'].iloc[-1]],
        y=[df_final['est_y'].iloc[-1]],
        z=[df_final['est_z'].iloc[-1]],
        mode='markers',
        name='End',
        marker=dict(color='purple', size=8, symbol='circle')
    ))

    fig.update_layout(
        title='Interactive 3D UKF & Savitzky-Golay Sensor Fusion',
        scene=dict(
            xaxis_title='East (meters)',
            yaxis_title='North (meters)',
            zaxis_title='Up (meters)',
            aspectmode='data' 
        ),
        legend=dict(
            yanchor="top",
            y=0.99,
            xanchor="left",
            x=0.01
        ),
        margin=dict(l=0, r=0, b=0, t=40)
    )

    fig.show()
    
    
if __name__ == "__main__" :
    raw_gps_data, imu_data = get_sensor_data("../data/acquisition_4sensors_20260506_180306")
    df_enu = project_geodetic_to_enu(raw_gps_data)
    df_enu["z"] = df_enu["z"] * 0 
    imu_freq = 208
    dt = 1/imu_freq
    gps_noise_std = 5.0
    accel_noise_std = 0.1 
    gyro_noise_std = 0.01 

    filtered_data_df = merge_sensors(
        df_enu,
        imu_data,
        hx,
        fx,
        dt
    )
    df_final = smooth_trajectory(filtered_data_df)
    plot_interactive_3d_trajectory(df_final, df_enu)
