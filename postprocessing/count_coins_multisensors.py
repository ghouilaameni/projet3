import argparse
import csv
import math
from pathlib import Path

import cv2
import numpy as np


EURO_COINS = {
    0.01: 16.25,
    0.02: 18.75,
    0.05: 21.25,
    0.10: 19.75,
    0.20: 22.25,
    0.50: 24.25,
    1.00: 23.25,
    2.00: 25.75,
}


def read_csv_rows(path):
    with open(path, newline="") as file:
        return list(csv.DictReader(file))


def resolve_path(acquisition_dir, stored_path):
    stored_path = Path(stored_path)
    acquisition_dir = Path(acquisition_dir)

    if stored_path.exists():
        return stored_path

    candidate = acquisition_dir / stored_path
    if candidate.exists():
        return candidate

    matches = list(acquisition_dir.rglob(stored_path.name))
    if matches:
        return matches[0]

    raise FileNotFoundError(f"Fichier introuvable : {stored_path}")


def choose_image_and_scan(acquisition_dir, image_index=None):
    acquisition_dir = Path(acquisition_dir)

    frames = read_csv_rows(acquisition_dir / "timestamps_frames.csv")
    scans = read_csv_rows(acquisition_dir / "timestamps_scans.csv")

    if not frames:
        raise RuntimeError("Aucune image dans timestamps_frames.csv")

    if not scans:
        raise RuntimeError("Aucun scan dans timestamps_scans.csv")

    if image_index is None:
        image_index = len(frames) // 2

    frame = frames[image_index]
    frame_timestamp = float(frame["timestamp"])

    closest_scan = min(
        scans,
        key=lambda row: abs(float(row["timestamp"]) - frame_timestamp)
    )

    scan_timestamp = float(closest_scan["timestamp"])

    image_path = resolve_path(acquisition_dir, frame["frame_path"])
    scan_path = resolve_path(acquisition_dir, closest_scan["scan_path"])

    return image_path, scan_path, abs(frame_timestamp - scan_timestamp)


def preprocess_image(image, debug_dir):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    blur = cv2.medianBlur(gray, 5)

    _, binary = cv2.threshold(
        blur,
        0,
        255,
        cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
    )

    kernel = np.ones((5, 5), np.uint8)

    binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
    binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)

    debug_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(debug_dir / "debug_gray.png"), gray)
    cv2.imwrite(str(debug_dir / "debug_binary.png"), binary)

    return binary


def detect_coins(image, debug_dir, min_area=500, min_circularity=0.70):
    binary = preprocess_image(image, debug_dir)

    contours, _ = cv2.findContours(
        binary,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    coins = []

    for contour in contours:
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)

        if area < min_area or perimeter == 0:
            continue

        circularity = 4 * math.pi * area / (perimeter ** 2)

        if circularity < min_circularity:
            continue

        moments = cv2.moments(contour)

        if moments["m00"] == 0:
            continue

        x = int(moments["m10"] / moments["m00"])
        y = int(moments["m01"] / moments["m00"])

        radius_px = math.sqrt(area / math.pi)
        diameter_px = 2 * radius_px

        coins.append({
            "x": x,
            "y": y,
            "radius_px": radius_px,
            "diameter_px": diameter_px,
            "area": area,
            "circularity": circularity,
        })

    coins.sort(key=lambda c: c["x"])
    return coins


def save_preview(image, coins, output_path):
    preview = image.copy()

    for i, coin in enumerate(coins):
        x = int(coin["x"])
        y = int(coin["y"])
        r = int(coin["radius_px"])

        cv2.circle(preview, (x, y), r, (0, 255, 0), 2)
        cv2.putText(
            preview,
            f"#{i}",
            (x - 15, y + 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 0, 255),
            2
        )

    cv2.imwrite(str(output_path), preview)


def classify_coin(diameter_mm):
    best_value = None
    best_diameter = None
    best_error = float("inf")

    for value, official_diameter in EURO_COINS.items():
        error = abs(diameter_mm - official_diameter)

        if error < best_error:
            best_value = value
            best_diameter = official_diameter
            best_error = error

    return best_value, best_diameter, best_error


def read_lidar_distance(scan_path, front_angle_deg=0.0, cone_deg=8.0):
    """
    Lit un scan LiDAR déjà filtré pendant l'acquisition.
    Comme MIN_DETECTION_ANGLE = -5 et MAX_DETECTION_ANGLE = 5,
    on considère que tous les points du fichier sont devant le LiDAR.

    Retourne :
    - distance médiane au plan en mètres
    - écart-type en mètres
    - nombre de points utilisés
    """
    rows = read_csv_rows(scan_path)

    if not rows:
        return None, None, 0

    columns = {name.lower(): name for name in rows[0].keys()}

    distances = []

    if "x" in columns and "y" in columns:
        for row in rows:
            x = float(row[columns["x"]])
            y = float(row[columns["y"]])

            distance = math.sqrt(x * x + y * y)

            # Si les valeurs sont en mm, on convertit en mètres.
            if distance > 20:
                distance = distance / 1000.0

            if distance > 0.05:
                distances.append(distance)

    else:
        distance_col = None

        for name in ["distance", "distance_m", "distance_mm", "range", "range_mm"]:
            if name in columns:
                distance_col = columns[name]
                break

        if distance_col is None:
            return None, None, 0

        for row in rows:
            distance = float(row[distance_col])

            if "mm" in distance_col.lower() or distance > 20:
                distance = distance / 1000.0

            if distance > 0.05:
                distances.append(distance)

    if len(distances) < 3:
        return None, None, len(distances)

    return float(np.median(distances)), float(np.std(distances)), len(distances)

def annotate_image(image, results, total):
    annotated = image.copy()

    for i, result in enumerate(results):
        x = int(result["x"])
        y = int(result["y"])
        r = int(result["radius_px"])

        if result["status"] == "OK":
            color = (0, 255, 0)
        else:
            color = (0, 165, 255)

        cv2.circle(annotated, (x, y), r, color, 2)

        text = (
            f"#{i} {result['value']:.2f} EUR "
            f"{result['diameter_mm']:.1f}mm {result['status']}"
        )

        cv2.putText(
            annotated,
            text,
            (max(10, x - r), max(25, y - r - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            color,
            2
        )

    cv2.putText(
        annotated,
        f"Total: {total:.2f} EUR",
        (30, 40),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.0,
        (255, 0, 0),
        3
    )

    return annotated


def save_results_csv(results, output_path):
    with open(output_path, "w", newline="") as file:
        writer = csv.writer(file)

        writer.writerow([
            "id",
            "x",
            "y",
            "diameter_px",
            "diameter_mm",
            "value_eur",
            "official_diameter_mm",
            "error_mm",
            "status"
        ])

        for i, result in enumerate(results):
            writer.writerow([
                i,
                result["x"],
                result["y"],
                result["diameter_px"],
                result["diameter_mm"],
                result["value"],
                result["official_diameter_mm"],
                result["error_mm"],
                result["status"]
            ])


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--acquisition", required=True)
    parser.add_argument("--reference_diameter_mm", type=float, required=True)
    parser.add_argument("--reference_index", type=int, default=None)
    parser.add_argument("--image_index", type=int, default=None)
    parser.add_argument("--front_angle_deg", type=float, default=0.0)

    args = parser.parse_args()

    acquisition_dir = Path(args.acquisition)
    debug_dir = acquisition_dir / "coin_debug"

    image_path, scan_path, dt = choose_image_and_scan(
        acquisition_dir,
        image_index=args.image_index
    )

    print("Image utilisée :", image_path)
    print("Scan LiDAR utilisé :", scan_path)
    print(f"Décalage image/scan : {dt:.3f} s")

    image = cv2.imread(str(image_path))

    if image is None:
        raise RuntimeError(f"Impossible de lire l'image : {image_path}")

    coins = detect_coins(image, debug_dir)

    if not coins:
        raise RuntimeError("Aucune pièce détectée. Vérifie le fond, la lumière et le debug_binary.png.")

    preview_path = acquisition_dir / "coins_preview.png"
    save_preview(image, coins, preview_path)

    print()
    print(f"Prévisualisation créée : {preview_path}")
    print("Ouvre cette image pour voir les indices des pièces.")
    print()

    for i, coin in enumerate(coins):
        print(
            f"#{i} : diamètre_px={coin['diameter_px']:.1f}, "
            f"circularité={coin['circularity']:.2f}"
        )

    if args.reference_index is None:
        reference_index = int(input("\nIndice de la pièce de référence : "))
    else:
        reference_index = args.reference_index

    reference_coin = coins[reference_index]
    mm_per_px = args.reference_diameter_mm / reference_coin["diameter_px"]

    print()
    print(f"Échelle calculée : {mm_per_px:.5f} mm/px")

    results = []
    total = 0.0

    for coin in coins:
        diameter_mm = coin["diameter_px"] * mm_per_px
        value, official_diameter, error = classify_coin(diameter_mm)

        if error <= 0.8:
            status = "OK"
            total += value
        else:
            status = "INCERTAIN"

        results.append({
            **coin,
            "diameter_mm": diameter_mm,
            "value": value,
            "official_diameter_mm": official_diameter,
            "error_mm": error,
            "status": status,
        })

    lidar_distance, lidar_std, lidar_points = read_lidar_distance(
        scan_path,
        front_angle_deg=args.front_angle_deg
    )

    print()
    print("Résultats :")
    for i, result in enumerate(results):
        print(
            f"Pièce #{i} : {result['value']:.2f} EUR | "
            f"{result['diameter_mm']:.2f} mm | "
            f"erreur {result['error_mm']:.2f} mm | "
            f"{result['status']}"
        )

    print()
    print(f"Total détecté fiable : {total:.2f} EUR")

    if lidar_distance is not None:
        print(f"Distance LiDAR au plan : {lidar_distance:.3f} m")
        print(f"Écart-type LiDAR : {lidar_std:.3f} m")
        print(f"Points LiDAR utilisés : {lidar_points}")
    else:
        print("Distance LiDAR non exploitable.")

    annotated = annotate_image(image, results, total)

    output_image = acquisition_dir / "coin_result.png"
    output_csv = acquisition_dir / "coin_result.csv"
    output_report = acquisition_dir / "coin_report.txt"

    cv2.imwrite(str(output_image), annotated)
    save_results_csv(results, output_csv)

    with open(output_report, "w") as file:
        file.write("Rapport comptage de pièces multi-capteurs\n")
        file.write("=========================================\n\n")
        file.write(f"Image : {image_path}\n")
        file.write(f"Scan LiDAR : {scan_path}\n")
        file.write(f"Décalage image/scan : {dt:.3f} s\n")
        file.write(f"Diamètre référence : {args.reference_diameter_mm:.2f} mm\n")
        file.write(f"Échelle : {mm_per_px:.6f} mm/px\n")
        file.write(f"Total détecté fiable : {total:.2f} EUR\n\n")

        if lidar_distance is not None:
            file.write(f"Distance LiDAR : {lidar_distance:.3f} m\n")
            file.write(f"Écart-type LiDAR : {lidar_std:.3f} m\n")
            file.write(f"Points LiDAR utilisés : {lidar_points}\n")
        else:
            file.write("Distance LiDAR non exploitable.\n")

    print()
    print("Fichiers générés :")
    print(output_image)
    print(output_csv)
    print(output_report)
    print(debug_dir / "debug_binary.png")


if __name__ == "__main__":
    main()