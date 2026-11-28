"""
train_and_evaluate_fire.py
==========================
Entrenamiento optimizado por Transfer Learning y auditoria completa del modelo
YOLO11n de deteccion de Humo (smoke) y Fuego (fire) para el DJI Mavic Mini 1.

Optimizaciones clave para CPU (AMD Ryzen AI 5 330):
1. Subconjunto balanceado y descorrelacionado (600 train / 150 val) extraido por
   muestreo estratificado con salto (stride) sobre D-Fire para evitar cuadros
   consecutivos casi identicos del mismo video.
2. Freeze de las primeras 10 capas del backbone COCO (freeze=10): reduce 60% el
   tiempo de backprop y evita olvidar bordes/texturas base.
3. Desactivacion de 'randaugment' y 'erasing=0.4' que destruian el color naranja
   de las llamas y tapaban columnas pequenas de humo.
4. Exportacion automatica del mejor peso a 'yolo11n_fire_smoke.pt' y generacion
   de mosaico visual de auditoria sobre imagenes reales de prueba.
"""

from __future__ import annotations

import os
import shutil
import time
from pathlib import Path
import cv2
import numpy as np
import torch
from ultralytics import YOLO


BASE_DIR = Path(r"c:\DjiMavic AI\ia-modelos")
SRC_DATASET = BASE_DIR / "datasets" / "dfire_subset"
DST_DATASET = BASE_DIR / "datasets" / "dfire_balanced"
RUNS_DIR = BASE_DIR / "runs"
FINAL_WEIGHTS = BASE_DIR / "yolo11n_fire_smoke.pt"


def classify_label_file(txt_path: Path) -> str:
    """Clasifica una imagen segun sus etiquetas: 'none', 'smoke', 'fire', o 'both'."""
    if not txt_path.exists():
        return "none"
    content = txt_path.read_text(encoding="utf-8", errors="ignore").strip()
    if not content:
        return "none"
    classes = set()
    for line in content.splitlines():
        parts = line.strip().split()
        if parts:
            classes.add(int(parts[0]))
    has_smoke = 0 in classes
    has_fire = 1 in classes
    if has_smoke and has_fire:
        return "both"
    if has_smoke:
        return "smoke"
    if has_fire:
        return "fire"
    return "none"


def build_strided_balanced_split(
    src_img_dir: Path,
    src_lbl_dir: Path,
    dst_img_dir: Path,
    dst_lbl_dir: Path,
    quotas: dict[str, int],
) -> dict[str, int]:
    dst_img_dir.mkdir(parents=True, exist_ok=True)
    dst_lbl_dir.mkdir(parents=True, exist_ok=True)

    buckets: dict[str, list[Path]] = {"smoke": [], "fire": [], "both": [], "none": []}
    for img_path in sorted(src_img_dir.glob("*.jpg")):
        lbl_path = src_lbl_dir / f"{img_path.stem}.txt"
        cat = classify_label_file(lbl_path)
        buckets[cat].append(img_path)

    selected_counts: dict[str, int] = {}
    for cat, target_n in quotas.items():
        pool = buckets[cat]
        if not pool or target_n <= 0:
            selected_counts[cat] = 0
            continue
        # Muestreo equiespaciado (stride) a lo largo de todo el pool ordenado para maxima diversidad de escenas
        indices = np.linspace(0, len(pool) - 1, min(target_n, len(pool)), dtype=int)
        chosen = [pool[i] for i in indices]
        selected_counts[cat] = len(chosen)

        for img_p in chosen:
            lbl_p = src_lbl_dir / f"{img_p.stem}.txt"
            shutil.copy2(img_p, dst_img_dir / img_p.name)
            if lbl_p.exists():
                shutil.copy2(lbl_p, dst_lbl_dir / lbl_p.name)
            else:
                (dst_lbl_dir / f"{img_p.stem}.txt").write_text("", encoding="utf-8")

    return selected_counts


def prepare_balanced_dataset() -> Path:
    yaml_path = DST_DATASET / "data.yaml"
    if yaml_path.exists():
        shutil.rmtree(DST_DATASET)

    print("[1/4] Construyendo dataset balanceado y descorrelacionado (dfire_balanced)...")
    train_quotas = {"smoke": 220, "fire": 190, "both": 140, "none": 50}  # Total = 600
    val_quotas = {"smoke": 55, "fire": 45, "both": 35, "none": 15}      # Total = 150

    tr_counts = build_strided_balanced_split(
        SRC_DATASET / "images" / "train",
        SRC_DATASET / "labels" / "train",
        DST_DATASET / "images" / "train",
        DST_DATASET / "labels" / "train",
        train_quotas,
    )
    va_counts = build_strided_balanced_split(
        SRC_DATASET / "images" / "test",
        SRC_DATASET / "labels" / "test",
        DST_DATASET / "images" / "val",
        DST_DATASET / "labels" / "val",
        val_quotas,
    )

    print(f"  -> Train (600 escenas): {tr_counts}")
    print(f"  -> Val   (150 escenas): {va_counts}")

    yaml_text = (
        f"path: {DST_DATASET.as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "names:\n"
        "  0: smoke\n"
        "  1: fire\n"
    )
    yaml_path.write_text(yaml_text, encoding="utf-8")
    return yaml_path


def train_model(data_yaml: Path) -> Path:
    print("\n[2/4] Iniciando entrenamiento Transfer Learning YOLO11n (12 epocas, freeze=10, imgsz=416)...")
    # Usar todos los hilos fisicos/logicos disponibles del Ryzen AI 5 330
    num_threads = max(4, os.cpu_count() or 8)
    torch.set_num_threads(num_threads)
    print(f"  -> PyTorch CPU Threads activos: {torch.get_num_threads()}")

    model = YOLO(str(BASE_DIR / "yolo11n.pt"))
    t0 = time.time()
    model.train(
        data=str(data_yaml),
        epochs=12,
        imgsz=416,
        batch=16,
        device="cpu",
        workers=0,              # Evita overhead de spawn multiproceso en Windows
        cache="ram",            # Carga las 600 imagenes en RAM una sola vez
        freeze=10,              # Congela backbone COCO (capas 0..9) -> 2x mas rapido y mejor convergencia
        cos_lr=True,            # Curva coseno suave de learning rate
        lr0=0.005,
        lrf=0.05,
        warmup_epochs=1.0,
        mosaic=0.5,
        close_mosaic=4,         # Ultimas 4 epocas con imagenes reales completas sin mosaico
        auto_augment=None,      # IMPORTANTE: No distorsionar los colores naturales del fuego/humo
        erasing=0.0,            # IMPORTANTE: No borrar focos pequenos de fuego/humo
        hsv_h=0.01,
        hsv_s=0.35,
        hsv_v=0.25,
        fliplr=0.5,
        project=str(RUNS_DIR),
        name="fire_smoke_v2",
        exist_ok=True,
        plots=True,
        verbose=True,
    )
    elapsed_min = (time.time() - t0) / 60.0
    print(f"  -> Entrenamiento completado en {elapsed_min:.1f} minutos.")

    best_pt = RUNS_DIR / "fire_smoke_v2" / "weights" / "best.pt"
    if not best_pt.exists():
        best_pt = RUNS_DIR / "fire_smoke_v2" / "weights" / "last.pt"

    shutil.copy2(best_pt, FINAL_WEIGHTS)
    print(f"  -> Pesos copiados a: {FINAL_WEIGHTS}")
    return FINAL_WEIGHTS


def audit_and_generate_visual_grid(weights_path: Path, data_yaml: Path) -> None:
    print("\n[3/4] Auditando metricas por clase y velocidad de inferencia...")
    model = YOLO(str(weights_path))
    metrics = model.val(data=str(data_yaml), imgsz=416, batch=16, device="cpu", workers=0, verbose=False)

    mp = float(metrics.box.mp)
    mr = float(metrics.box.mr)
    map50 = float(metrics.box.map50)
    map50_95 = float(metrics.box.map)

    print("\n================ RESULTADOS DE AUDITORIA ================")
    print(f"Global      -> Precision: {mp*100:.1f}% | Recall: {mr*100:.1f}% | mAP@50: {map50*100:.1f}% | mAP@50-95: {map50_95*100:.1f}%")
    names = {0: "smoke (Humo)", 1: "fire (Fuego)"}
    for i, cls_idx in enumerate(metrics.box.ap_class_index):
        c_p = float(metrics.box.p[i])
        c_r = float(metrics.box.r[i])
        c_ap50 = float(metrics.box.ap50[i])
        c_ap = float(metrics.box.ap[i])
        print(
            f"Clase {cls_idx} [{names.get(int(cls_idx), str(cls_idx))}] -> "
            f"Precision: {c_p*100:.1f}% | Recall: {c_r*100:.1f}% | mAP@50: {c_ap50*100:.1f}% | mAP@50-95: {c_ap*100:.1f}%"
        )

    # Auditar Tasa de Falsas Alarmas sobre las 15 imagenes de fondo vacio (none) en validacion
    val_img_dir = DST_DATASET / "images" / "val"
    val_lbl_dir = DST_DATASET / "labels" / "val"
    neg_imgs = [
        p for p in sorted(val_img_dir.glob("*.jpg"))
        if classify_label_file(val_lbl_dir / f"{p.stem}.txt") == "none"
    ]
    false_alarm_imgs = 0
    for np_img in neg_imgs:
        res = model.predict(str(np_img), imgsz=416, conf=0.45, verbose=False)[0]
        if res.boxes is not None and len(res.boxes) > 0:
            false_alarm_imgs += 1

    print(
        f"Prueba Anti-Falsas Alarmas (conf>=0.45 en fondos sin fuego): "
        f"{false_alarm_imgs}/{len(neg_imgs)} falsos positivos ({(1 - false_alarm_imgs/max(1, len(neg_imgs)))*100:.1f}% limpios)"
    )

    # Crear mosaico visual 2x3 con predicciones reales vs Ground Truth sobre imagenes de prueba
    print("\n[4/4] Generando mosaico visual de inspeccion (audit_predictions_grid.jpg)...")
    sample_cats = ["smoke", "smoke", "fire", "fire", "both", "none"]
    used: set[Path] = set()
    tiles: list[np.ndarray] = []

    for cat in sample_cats:
        candidates = [
            p for p in sorted(val_img_dir.glob("*.jpg"))
            if classify_label_file(val_lbl_dir / f"{p.stem}.txt") == cat and p not in used
        ]
        if not candidates:
            continue
        chosen = candidates[len(candidates) // 2]
        used.add(chosen)

        img = cv2.imread(str(chosen))
        if img is None:
            continue
        img = cv2.resize(img, (480, 320))
        res = model.predict(img, imgsz=416, conf=0.32, verbose=False)[0]

        if res.boxes is not None:
            for b in res.boxes:
                x1, y1, x2, y2 = [int(v) for v in b.xyxy[0].tolist()]
                cls_id = int(b.cls[0].item())
                conf = float(b.conf[0].item())
                lbl = "FIRE" if cls_id == 1 else "SMOKE"
                col = (0, 65, 255) if cls_id == 1 else (255, 190, 40)
                cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
                cv2.putText(
                    img, f"{lbl} {conf*100:.0f}%", (x1, max(20, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2
                )

        cv2.rectangle(img, (0, 0), (480, 28), (20, 20, 20), -1)
        cv2.putText(
            img,
            f"Real: {cat.upper()} ({chosen.name})",
            (10, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (220, 255, 220),
            1,
        )
        tiles.append(img)

    if len(tiles) == 6:
        row1 = np.hstack(tiles[:3])
        row2 = np.hstack(tiles[3:6])
        grid = np.vstack([row1, row2])
        out_grid = RUNS_DIR / "fire_smoke_v2" / "audit_predictions_grid.jpg"
        cv2.imwrite(str(out_grid), grid)
        print(f"  -> Mosaico guardado en: {out_grid}")


if __name__ == "__main__":
    yaml_file = prepare_balanced_dataset()
    best_w = train_model(yaml_file)
    audit_and_generate_visual_grid(best_w, yaml_file)
