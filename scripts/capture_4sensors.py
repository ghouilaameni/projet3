import time
import shutil
import argparse
import traceback
import threading
from pathlib import Path

#from core.calibration import load_calibration, undistort_image
from sensors.CAMERA import Camera
from sensors.LIDAR import LIDAR
from sensors.GNSS import GNSS
from sensors.IMU import initialize_sensors, read_IMU
from utils import Button, LED, create_acquisition_directory, CSVHandler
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
    if reason:
        print(f"Acquisition interrompue : {reason}")
    elif state.get("session_dir") is not None:
        print(f"Acquisition arrêtée : {state['session_dir']}")
    reset_session_state(state)
    led.off()


def toggle_acquisition(state, led, lock):
    with lock:
        if not state["is_acquiring"]:
            start_acquisition(state, led)
        else:
            stop_acquisition(state, led)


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
            timestamp, raw_scan, points = lidar.read_scan()

            with lock:
                if state["is_acquiring"]:
                    idx = state["scan_index"]

                    # 1. Sauvegarder le scan
                    lidar.save_scan_sequence(
                        scan=points,
                        directory=state["scans_dir"],
                        index=idx,
                    )

                    # 2. Reconstruire explicitement le chemin du fichier sauvegardé
                    scan_path = state["scans_dir"] / f"scan_{idx:06d}.csv"

                    # 3. Écrire timestamp + chemin dans timestamps_scans.csv
                    state["csv_scans"].append_row([
                        timestamp,
                        str(scan_path),
                    ])

                    state["scan_index"] += 1

        except Exception:
            print("[ERREUR LIDAR]")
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
