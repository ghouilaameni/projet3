import os
import time
import shutil
import argparse
import traceback
import threading
from pathlib import Path
from datetime import datetime, timezone

import pymap3d as pm
import folium

#from core.calibration import load_calibration, undistort_image
from sensors.CAMERA import Camera
from sensors.LIDAR import LIDAR
from sensors.GNSS import GNSS
from sensors.IMU import initialize_sensors, read_IMU
from utils import Button, LED, create_acquisition_directory, CSVHandler
from utils.data_utils import get_sensor_data, project_geodetic_to_enu
from postprocessing.merge_sensors import (
    merge_sensors, smooth_trajectory, hx, fx,
)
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

ACQUISITION_PATH = Path(ACQUISITION_ROOT)


def start_acquisition(state, led):
    session_dir, subdirs = create_acquisition_directory(
        root_dir=ACQUISITION_ROOT,
        prefix="acquisition_4sensors",
        subdirs=["images", "scans"],
    )

    state.update({
        "is_acquiring": True,
        "session_dir": session_dir,
        "images_dir": subdirs["images"],
        "scans_dir": subdirs["scans"],
        "frame_index": 0,
        "scan_index": 0,
        "imu_index": 0,
        "gnss_index": 0,
    })

    shutil.copyfile("config/parameters.py", str(session_dir / "parameters.py"))

    state["csv_frames"] = CSVHandler(str(session_dir / "timestamps_frames.csv"))
    state["csv_frames"].create_csv_with_header(["timestamp", "frame_path"])

    state["csv_scans"] = CSVHandler(str(session_dir / "timestamps_scans.csv"))
    state["csv_scans"].create_csv_with_header(["timestamp", "scan_path"])

    state["csv_imu"] = CSVHandler(str(session_dir / "imu.csv"))
    state["csv_imu"].create_csv_with_header([
        "timestamp", "imu_index",
        "accel_x_g", "accel_y_g", "accel_z_g",
        "gyro_x_dps", "gyro_y_dps", "gyro_z_dps",
        "magneto_x_dps", "magneto_y_dps", "magneto_z_dps",
    ])

    state["csv_gnss"] = CSVHandler(str(session_dir / "gnss.csv"))
    state["csv_gnss"].create_csv_with_header([
        "timestamp", "gnss_index", "reception_ok", "utc",
        "latitude_dd", "longitude_dd", "altitude_m",
        "satellites", "cog_deg", "sog",
    ])

    led.on()
    print(f"Acquisition 4 capteurs démarrée : {session_dir}")


def reset_session_state(state):
    state.update({
        "is_acquiring": False,
        "session_dir": None,
        "images_dir": None,
        "scans_dir": None,
        "frame_index": 0,
        "scan_index": 0,
        "imu_index": 0,
        "gnss_index": 0,
        "csv_frames": None,
        "csv_scans": None,
        "csv_imu": None,
        "csv_gnss": None,
    })


def stop_acquisition(state, led, reason=None):
    """Arrête l'acquisition et retourne le chemin du dossier de session."""
    session_dir = state.get("session_dir")
    if reason:
        print(f"Acquisition interrompue : {reason}")
    elif session_dir is not None:
        print(f"Acquisition arrêtée : {session_dir}")
    reset_session_state(state)
    led.off()
    return session_dir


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


def toggle_acquisition(state, led, lock):
    with lock:
        if not state["is_acquiring"]:
            start_acquisition(state, led)
        else:
            session_dir = stop_acquisition(state, led)
            # Lancer le post-traitement dans un thread séparé
            # pour ne pas bloquer l'interface bouton
            threading.Thread(
                target=run_postprocessing,
                args=(session_dir,),
                daemon=True
            ).start()


def camera_worker(camera, calibration, state, lock, stop_event, extension="jpg"):
    while not stop_event.is_set():
        try:
            frame = camera.capture_frame()
            if calibration is not None:
                frame = undistort_image(frame, calibration)
            timestamp = time.time()

            with lock:
                if state["is_acquiring"]:
                    idx = state["frame_index"]
                    path = camera.save_frame_sequence(
                        frame=frame,
                        directory=state["images_dir"],
                        index=idx,
                        extension=extension,
                    )
                    state["csv_frames"].append_row([timestamp, path])
                    state["frame_index"] += 1
        except Exception:
            traceback.print_exc()
            with lock:
                stop_acquisition(state, led=DummyLed(), reason="erreur caméra")
            time.sleep(0.1)

        time.sleep(0.001)


def lidar_worker(lidar, state, lock, stop_event):
    while not stop_event.is_set():
        try:
            timestamp, _scan, points = lidar.read_scan()
            with lock:
                if state["is_acquiring"]:
                    idx = state["scan_index"]
                    path = lidar.save_scan_sequence(
                        scan=points,
                        directory=state["scans_dir"],
                        index=idx,
                    )
                    state["csv_scans"].append_row([timestamp, path])
                    state["scan_index"] += 1
        except Exception:
            traceback.print_exc()
            time.sleep(0.1)

        time.sleep(0.001)


def imu_worker(state, lock, stop_event):
    interval = 1.0 / min(ACCEL_FREQ, GYRO_FREQ)
    while not stop_event.is_set():
        start = time.time()
        try:
            timestamp = time.time()
            ax, ay, az, gx, gy, gz, mx, my, mz = read_IMU(LSM6DSO_ADDR,LIS3MDL_ADDR, ACCEL_RANGE, GYRO_RANGE, MAGNETO_RANGE)
            with lock:
                if state["is_acquiring"]:
                    idx = state["imu_index"]
                    state["csv_imu"].append_row([timestamp, idx, ax, ay, az, gx, gy, gz, mx, my, mz])
                    state["imu_index"] += 1
        except Exception:
            traceback.print_exc()
            time.sleep(0.1)

        time.sleep(max(0.0, interval - (time.time() - start)))


def gnss_worker(gnss, state, lock, stop_event, period=1.0):
    while not stop_event.is_set():
        start = time.time()
        try:
            gnss.update()
            timestamp = gnss.timestamp if getattr(gnss, "reception_ok", False) else time.time()
            with lock:
                if state["is_acquiring"]:
                    idx = state["gnss_index"]
                    state["csv_gnss"].append_row([
                        timestamp,
                        idx,
                        gnss.reception_ok,
                        str(gnss.utc),
                        gnss.latitude.coordinates_DD,
                        gnss.longitude.coordinates_DD,
                        gnss.altitude,
                        gnss.number_satellites,
                        gnss.COG,
                        gnss.SOG,
                    ])
                    state["gnss_index"] += 1
        except Exception:
            traceback.print_exc()
            time.sleep(0.2)

        time.sleep(max(0.0, period - (time.time() - start)))


class DummyLed:
    def off(self):
        pass


def main(calibration_file=None):
    print("Initialisation caméra...")
    camera = Camera()
    camera.configure()
    camera.start()
    camera.warmup()
    calibration = load_calibration(calibration_file) if calibration_file else None

    print("Initialisation LiDAR...")
    lidar = LIDAR(
        PORT_LIDAR,
        quality_threshold=QUALITY_THRESHOLD,
        min_angle=MIN_DETECTION_ANGLE,
        max_angle=MAX_DETECTION_ANGLE,
        min_range=MIN_DETECTION_RANGE,
        max_range=MAX_DETECTION_RANGE,
    )
    lidar.start()
    lidar.warmup()

    print("Initialisation GNSS...")
    gnss = GNSS(1, GNSS_DEVICE_ADDR)
    gnss.initialisation(GNSS_MODES[MODE_GNSS])

    print("Initialisation IMU...")
    initialize_sensors(LSM6DSO_ADDR, LIS3MDL_ADDR, ACCEL_RANGE, ACCEL_FREQ, GYRO_RANGE, GYRO_FREQ, MAGNETO_RANGE, MAGNETO_FREQ)

    print("Initialisation bouton / LED...")
    button = Button.Button(PORT_BUTTON)
    led = LED.LED(PORT_LED)
    ACQUISITION_PATH.mkdir(parents=True, exist_ok=True)

    state = {}
    reset_session_state(state)

    lock = threading.Lock()
    stop_event = threading.Event()

    threads = [
        threading.Thread(target=camera_worker, args=(camera, calibration, state, lock, stop_event), daemon=True),
        threading.Thread(target=lidar_worker, args=(lidar, state, lock, stop_event), daemon=True),
        threading.Thread(target=imu_worker, args=(state, lock, stop_event), daemon=True),
        threading.Thread(target=gnss_worker, args=(gnss, state, lock, stop_event), daemon=True),
    ]

    print("Bouton : démarrer / arrêter l'acquisition 4 capteurs. Ctrl+C : quitter.")

    try:
        for thread in threads:
            thread.start()

        while True:
            if button.is_pressed():
                toggle_acquisition(state, led, lock)
                button.wait_for_release()
                time.sleep(0.05)
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\nArrêt demandé.")

    finally:
        stop_event.set()
        for thread in threads:
            thread.join(timeout=1.0)

        with lock:
            if state["is_acquiring"]:
                stop_acquisition(state, led, reason="arrêt programme")

        led.off()
        button.cleanup()
        led.cleanup()
        camera.stop()
        lidar.stop()
        gnss.disable_power()
        print("Ressources libérées.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Acquisition brute caméra + LiDAR + GNSS + IMU.")
    parser.add_argument("--calibration_file", type=str, default=None)
    args = parser.parse_args()
    main(args.calibration_file)
