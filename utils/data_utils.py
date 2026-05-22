import pandas as pd
import os
import pymap3d as pm
from scipy.interpolate import interp1d
import numpy as np


def get_sensor_data(data_path):
    """
    Charge les fichiers CSV bruts et orchestre le pipeline de prétraitement.
    """
    gps_data_path = os.path.join(data_path, "gnss.csv")
    imu_data_path = os.path.join(data_path, "imu.csv")
    
    gps_data_raw = pd.read_csv(gps_data_path)
    imu_data = pd.read_csv(imu_data_path)
    initial_count = len(gps_data_raw)
    
    gps_data_raw = gps_data_raw[gps_data_raw['reception_ok'] == True].reset_index(drop=True)
    
    dropped = initial_count - len(gps_data_raw)
    if dropped > 0:
        print(f"[Filtrage Matériel] {dropped} points supprimés (reception_ok == False).")
        
    try : 
        magneto_x_init = gps_data_raw['magneto_x'].values[0]
        magneto_y_init = gps_data_raw['magneto_y'].values[0]
        magneto_z_init = gps_data_raw['magneto_z'].values[0]
        init_yaw = calculate_initial_yaw(gps_data_raw, imu_data)
    except Exception as e:
        try : 
            magneto_x_init = gps_data_raw['magneto_x_dps'].values[0]
            magneto_y_init = gps_data_raw['magneto_y_dps'].values[0]
            magneto_z_init = gps_data_raw['magneto_z_dps'].values[0]
            init_yaw = calculate_initial_yaw(gps_data_raw, imu_data)
        except Exception as e:
            print(f"[Erreur de Chargement] Impossible de charger les données magnétiques : {e}")
            init_yaw = 0.0
    print(f"[Orientation Initiale] Yaw initial calculé : {np.degrees(init_yaw):.2f}°")
    
    return gps_data_raw, imu_data , init_yaw


def project_geodetic_to_enu(gps_data):
    """
    Convertit les coordonnées géodésiques (Latitude, Longitude, Altitude) 
    en coordonnées cartésiennes locales ENU (East, North, Up) en prenant 
    le premier point comme origine (0,0,0).
    """
    df = gps_data.copy()
    
    if len(df) == 0:
        return df

    
    lat0 = df['latitude_dd'].iloc[0]
    lon0 = df['longitude_dd'].iloc[0]
    alt0 = df['altitude_m'].iloc[0]

    e, n, u = pm.geodetic2enu(
        df['latitude_dd'].values, 
        df['longitude_dd'].values, 
        df['altitude_m'].values,
        lat0, lon0, alt0
    )
    
    df['x'] = e
    df['y'] = n
    df['z'] = u
    
    return df

def interpolate_gps(gps_data, imu_data, kind='linear'):
    """
    Interpolates GPS coordinates to match IMU timestamps.
    kind: 'linear' or 'quadratic'
    """
    t_gps = gps_data['timestamp'].values
    t_imu = imu_data['timestamp'].values
    
    interp_x = interp1d(t_gps, gps_data['x'].values, kind=kind, fill_value="extrapolate")
    interp_y = interp1d(t_gps, gps_data['y'].values, kind=kind, fill_value="extrapolate")
    interp_z = interp1d(t_gps, gps_data['z'].values, kind=kind, fill_value="extrapolate")
    
    synced_gps = pd.DataFrame({
        'timestamp': t_imu,
        'x': interp_x(t_imu),
        'y': interp_y(t_imu),
        'z': interp_z(t_imu)
    })
    
    return synced_gps



def calculate_initial_yaw(gps_data_raw, imu_data):
    ax = imu_data['accel_x_g'].values[0]
    ay = imu_data['accel_y_g'].values[0]
    az = imu_data['accel_z_g'].values[0]
    
    mx = gps_data_raw['magneto_x'].values[0]
    my = gps_data_raw['magneto_y'].values[0]
    mz = gps_data_raw['magneto_z'].values[0]
    
    g = np.array([ax, ay, az])
    g = g / np.linalg.norm(g)
    
    m = np.array([mx, my, mz])
    m = m / np.linalg.norm(m)
    
    east = np.cross(g, m)
    east = east / np.linalg.norm(east)
    
    north = np.cross(east, g)
    north = north / np.linalg.norm(north)
    
    forward = np.array([0, 1, 0]) 

    forward_north = np.dot(forward, north)
    forward_east = np.dot(forward, east)

    init_yaw = np.arctan2(forward_east, forward_north)
    
    return init_yaw


def filter_kinematic_spikes(gps_data, max_speed_threshold=12.0):
    """
    Exclut les points dont la vitesse instantanée induite dépasse un seuil physique.
    Utile pour éliminer les bonds instantanés dus aux erreurs de trajets multiples.
    """
    df = gps_data.copy()
    
    dt = df["timestamp"].diff()
    dx = df['x'].diff()
    dy = df['y'].diff()
    
    distance_step = np.sqrt(dx**2 + dy**2)
    
    dt_protected = np.where(dt == 0, 0.001, dt)
    calculated_speed = distance_step / dt_protected
    
    speed_mask = (calculated_speed <= max_speed_threshold) | calculated_speed.isna()
    
    initial_count = len(df)
    df = df[speed_mask].reset_index(drop=True)
    
    dropped = initial_count - len(df)
    if dropped > 0:
        print(f"[Filtrage Cinématique] {dropped} points supprimés (vitesse > {max_speed_threshold} m/s).")
        
    return df

