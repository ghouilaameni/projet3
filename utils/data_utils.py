import pandas as pd
import os
import pymap3d as pm
from scipy.interpolate import interp1d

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
    return gps_data_raw, imu_data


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