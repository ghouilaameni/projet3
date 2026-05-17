import numpy as np
import pandas as pd
from filterpy.common import Q_discrete_white_noise
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation as R
from filterpy.kalman import UnscentedKalmanFilter, MerweScaledSigmaPoints
import os
import pymap3d as pm
from scipy.linalg import svd
import plotly.graph_objects as go
import matplotlib.pyplot as plt 
from scipy.signal import savgol_filter

from utils.data_utils import get_sensor_data, project_geodetic_to_enu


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


def merge_sensors(gps_data, imu_data, hx, fx, dt):
    dim_x = 9
    dim_z = 3

    points = MerweScaledSigmaPoints(
        n=dim_x, 
        alpha=1e-3,  
        beta=2.0,    
        kappa=0.0,   
        subtract=residual_x
    )

    ukf = UnscentedKalmanFilter(
        dim_x=dim_x, dim_z=dim_z, dt=dt, fx=fx, hx=hx, points=points,
        x_mean_fn=state_mean, residual_x=residual_x
    )

    first_imu = imu_data.iloc[0]
    ax0 = first_imu['accel_x_g'] * 9.80665
    ay0 = first_imu['accel_y_g'] * 9.80665
    az0 = first_imu['accel_z_g'] * 9.80665
    
    init_roll = np.arctan2(ay0, az0)
    init_pitch = np.arctan2(-ax0, np.sqrt(ay0**2 + az0**2))
    init_yaw = 0.0 
    
    ukf.x = np.array([0., 0., 0., 0., 0., 0., init_roll, init_pitch, init_yaw])
    ukf.P = np.diag([5.0, 5.0, 5.0, 1.0, 1.0, 1.0, 0.5, 0.5, 0.5]) ** 2


    q_pos = 0.01
    q_vel = 0.05
    q_rot = np.deg2rad(0.1)
    ukf.Q = np.diag([q_pos, q_pos, q_pos, q_vel, q_vel, q_vel, q_rot, q_rot, q_rot]) ** 2

    ukf.R = np.eye(dim_z) * (5.0 ** 2)

    filtered_states = []
    gps_idx = 0
    gps_timestamps = gps_data['timestamp'].values

    for i, row in imu_data.iterrows():
        t_current = row['timestamp']

        ax = row['accel_x_g'] * 9.80665
        ay = row['accel_y_g'] * 9.80665
        az = row['accel_z_g'] * 9.80665
        wx = np.deg2rad(row['gyro_x_dps'])
        wy = np.deg2rad(row['gyro_y_dps'])
        wz = np.deg2rad(row['gyro_z_dps'])

        imu_accel = [ax, ay, az, wx, wy, wz]

        ukf.P = (ukf.P + ukf.P.T) / 2.0
        np.fill_diagonal(ukf.P, ukf.P.diagonal() + 1e-9)
        
        ukf.predict(dt=dt, u=imu_accel)
        
        for idx in [6, 7, 8]:
            ukf.x[idx] = normalize_angle(ukf.x[idx])

        if gps_idx < len(gps_timestamps) and t_current >= gps_timestamps[gps_idx]:
            gps_row = gps_data.iloc[gps_idx]
            z = np.array([gps_row['x'], gps_row['y'], gps_row['z']])
            ukf.update(z)
            gps_idx += 1
            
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
