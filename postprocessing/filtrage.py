import argparse
import os
import traceback
import pymap3d as pm
import folium
import pandas as pd
from datetime import datetime, timezone
from config import (
    PORT_BUTTON,
    PORT_LED,
    ACQUISITION_ROOT,
    PORT_LIDAR,
    QUALITY_THRESHOLD,
    MIN_DETECTION_ANGLE,
    MAX_DETECTION_ANGLE,
    MIN_DETECTION_RANGE,
    MAX_DETECTION_RANGE,
    GNSS_DEVICE_ADDR,
    GNSS_MODES,
    MODE_GNSS,
    LSM6DSO_ADDR,
    LIS3MDL_ADDR,
    ACCEL_RANGE,
    ACCEL_FREQ,
    GYRO_RANGE,
    GYRO_FREQ,
    MAGNETO_RANGE,
    MAGNETO_FREQ,
)

# FONCTION PRINCIPAL à appeler pour le postprocessing
def run_postprocessing(session_dir):
    """
    Lance le pipeline de post-traitement sur une acquisition terminée :
    1. Charge gnss.csv + imu.csv
    2. Projette GPS → ENU
    3. Applique le filtre UKF (fusion GPS + IMU)
    4. Lisse avec Savitzky-Golay
    5. Reconvertit ENU → latitude/longitude
    6. Exporte en fichier GPX
    """
    if session_dir is None:
        print("[Post-traitement] Pas de dossier d'acquisition, abandon.")
        return

    session_dir = str(session_dir)
    print(f"[Post-traitement] Démarrage sur : {session_dir}")

    try:
        # 1. Charger les données brutes
        raw_gps_data, imu_data = get_sensor_data(session_dir)

        if len(raw_gps_data) < 2:
            print("[Post-traitement] Pas assez de points GPS, abandon.")
            return
        if len(imu_data) < 10:
            print("[Post-traitement] Pas assez de données IMU, abandon.")
            return

        # 2. Sauvegarder l'origine GPS pour la reconversion
        lat0 = raw_gps_data['latitude_dd'].iloc[0]
        lon0 = raw_gps_data['longitude_dd'].iloc[0]
        alt0 = raw_gps_data['altitude_m'].iloc[0]
        print(f"[Post-traitement] Origine GPS : lat={lat0:.6f}, lon={lon0:.6f}, alt={alt0:.1f}m")

        # 3. Projection géodésique → ENU
        df_enu = project_geodetic_to_enu(raw_gps_data)
        df_enu["z"] = df_enu["z"] * 0  # Altitude GPS trop bruitée

        # 4. Fusion UKF
        imu_freq = ACCEL_FREQ  # Utilise la fréquence configurée
        dt = 1.0 / imu_freq
        print(f"[Post-traitement] Fusion UKF ({len(imu_data)} IMU, {len(df_enu)} GPS, dt={dt:.6f}s)...")

        filtered_data_df = merge_sensors(df_enu, imu_data, hx, fx, dt)
        print(f"[Post-traitement] Fusion terminée : {len(filtered_data_df)} points.")

        # 5. Lissage Savitzky-Golay
        # smooth_trajectory utilise window_size=500 par défaut,
        # il faut au moins 501 points IMU sinon le filtre échoue.
        if len(filtered_data_df) < 502:
            print(f"[Post-traitement] Acquisition trop courte ({len(filtered_data_df)} points), lissage avec fenêtre réduite.")
            window = max(5, len(filtered_data_df) // 2)
            if window % 2 == 0:
                window += 1
            df_final = smooth_trajectory(filtered_data_df, window_size=window)
        else:
            df_final = smooth_trajectory(filtered_data_df)

        # 6. Reconversion ENU → latitude/longitude
        df_final = project_enu_to_geodetic(df_final, lat0, lon0, alt0)

        # 7. Sous-échantillonnage à ~1 Hz pour le GPX
        step = max(1, imu_freq)
        df_gpx = df_final.iloc[::step].reset_index(drop=True)
        imu_timestamps = imu_data['timestamp'].values[::step]
        min_len = min(len(df_gpx), len(imu_timestamps))
        df_gpx = df_gpx.iloc[:min_len]
        imu_timestamps = imu_timestamps[:min_len]

        # 8. Export GPX
        gpx_path = os.path.join(session_dir, "trajectory_fused.gpx")
        export_to_gpx(df_gpx, gpx_path, timestamps=imu_timestamps)

        # 9. Export carte HTML
        html_path = os.path.join(session_dir, "trajectory_map.html")
        export_to_html_map(df_gpx, html_path)

        print(f"[Post-traitement] Terminé !")
        print(f"  → GPX  : {gpx_path}")
        print(f"  → Carte : {html_path}")

    except Exception:
        print("[Post-traitement] Erreur pendant le post-traitement :")
        traceback.print_exc()

# Fonction qui charge les données (gps et imu)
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

# Fonction qui projete les coord du GPS en ENU (East North Up)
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

# Application UKF
# def merge_sensors
from postprocessing.merge_sensors import (merge_sensors, smooth_trajectory, hx, fx)

# Fonction du lisse...
# def smooth_trajectory

# ENU to GPS
def project_enu_to_geodetic(df, lat0, lon0, alt0, x_col='x_smoothed', y_col='y_smoothed', z_col='z_smoothed'):
    """
    Reconvertit les coordonnées ENU (East, North, Up) en coordonnées
    géodésiques (latitude, longitude, altitude) à partir du point d'origine.
    """
    df = df.copy()
    lat, lon, alt = pm.enu2geodetic(
        df[x_col].values, df[y_col].values, df[z_col].values,
        lat0, lon0, alt0
    )
    df['latitude_dd'] = lat
    df['longitude_dd'] = lon
    df['altitude_m'] = alt
    return df

# Exportation en une carte avec html
def export_to_html_map(df, output_path):
    """
    Génère une carte HTML interactive (Leaflet via folium) montrant
    la trajectoire fusionnée avec marqueurs de départ et d'arrivée.
    """
    lats = df['latitude_dd'].values
    lons = df['longitude_dd'].values

    # Centrer la carte sur le milieu de la trajectoire
    center_lat = (lats.min() + lats.max()) / 2
    center_lon = (lons.min() + lons.max()) / 2

    m = folium.Map(location=[center_lat, center_lon], zoom_start=17, tiles='OpenStreetMap')

    # Tracer la trajectoire
    coords = list(zip(lats, lons))
    folium.PolyLine(
        coords,
        color='#2196F3',
        weight=4,
        opacity=0.8,
        tooltip='Trajectoire fusionnée UKF'
    ).add_to(m)

    # Marqueur de départ (vert)
    folium.Marker(
        location=[lats[0], lons[0]],
        popup='Départ',
        icon=folium.Icon(color='green', icon='play', prefix='fa')
    ).add_to(m)

    # Marqueur d'arrivée (rouge)
    folium.Marker(
        location=[lats[-1], lons[-1]],
        popup='Arrivée',
        icon=folium.Icon(color='red', icon='stop', prefix='fa')
    ).add_to(m)

    # Ajuster le zoom pour voir toute la trajectoire
    m.fit_bounds([[lats.min(), lons.min()], [lats.max(), lons.max()]])

    m.save(output_path)
    print(f"[HTML] Carte exportée : {output_path}")

# Export to gpx
def export_to_gpx(df, output_path, timestamps=None):
    """
    Exporte une trajectoire (latitude, longitude, altitude) en fichier GPX.
    """
    gpx_header = """<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="ITIPhone-UKF-Fusion"
     xmlns="http://www.topografix.com/GPX/1/1">
  <trk>
    <name>ITIPhone Fused Trajectory</name>
    <trkseg>
"""
    gpx_footer = """    </trkseg>
  </trk>
</gpx>
"""
    with open(output_path, 'w', encoding='utf-8') as f:
        f.write(gpx_header)
        for i, row in df.iterrows():
            lat = row['latitude_dd']
            lon = row['longitude_dd']
            alt = row['altitude_m']
            f.write(f'      <trkpt lat="{lat:.8f}" lon="{lon:.8f}">\n')
            f.write(f'        <ele>{alt:.2f}</ele>\n')
            if timestamps is not None:
                ts = timestamps[i] if hasattr(timestamps, '__getitem__') else timestamps.iloc[i]
                dt_utc = datetime.fromtimestamp(ts, tz=timezone.utc)
                f.write(f'        <time>{dt_utc.strftime("%Y-%m-%dT%H:%M:%SZ")}</time>\n')
            f.write(f'      </trkpt>\n')
        f.write(gpx_footer)
    print(f"[GPX] Fichier exporté : {output_path}")

def main(session_dir):
    if session_dir:
        print(session_dir)
        run_postprocessing(session_dir)
    else :
        print('Error')

if __name__ == "__main__" :
    parser = argparse.ArgumentParser(description="Acquisition brute caméra + LiDAR + GNSS + IMU.")
    parser.add_argument("--session_dir", type=str, default=None)
    args = parser.parse_args()
    main(args.session_dir)