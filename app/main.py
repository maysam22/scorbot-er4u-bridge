"""Vision / machine-learning API for Maysam's SCORBOT-ER 4u project.

Run (from the package folder):
    uvicorn app.main:app --host 127.0.0.1 --port 8000

Safety: this API never talks to the robot and never writes to a PLC.
It only looks at images, returns PASS/FAIL, and stores labelled
examples (correct moves vs mistakes) for later model training.
"""
from __future__ import annotations

import json
import os
import re
import uuid
from datetime import datetime, timezone
from pathlib import Path

from fastapi import FastAPI, File, Form, Header, HTTPException, UploadFile
from fastapi.responses import JSONResponse

from app.vision import predict_image

app = FastAPI(title="SCORBOT-ER 4u Vision API", version="1.0.0")
PACKAGE_ROOT = Path(__file__).resolve().parent.parent


def dataset_dir() -> Path:
    return Path(os.getenv("DATASET_DIR", PACKAGE_ROOT / "dataset"))


def data_dir() -> Path:
    return Path(os.getenv("DATA_DIR", PACKAGE_ROOT / "data"))


def angle_tolerance() -> float:
    try:
        return float(os.getenv("ANGLE_TOLERANCE_DEG", "10"))
    except ValueError:
        return 10.0


def check_api_key(x_api_key: str | None) -> None:
    expected = os.getenv("ROBOT_API_KEY", "").strip()
    if expected and x_api_key != expected:
        raise HTTPException(status_code=401, detail="invalid_or_missing_api_key")


def append_jsonl(path: Path, record: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(record, ensure_ascii=False) + "\n")


def read_jsonl(path: Path) -> list[dict]:
    if not path.exists():
        return []
    records = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line:
            try:
                records.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return records


def count_images(folder: Path) -> int:
    if not folder.exists():
        return 0
    return sum(1 for p in folder.iterdir() if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"})


@app.get("/health")
def health() -> dict:
    return {"status": "ok", "service": "scorbot-er4u-vision-api", "version": "1.0.0"}


@app.get("/model/info")
def model_info(x_api_key: str | None = Header(default=None)) -> dict:
    check_api_key(x_api_key)
    return {
        "model": "rule_based_v1",
        "model_trained": False,
        "description": "OpenCV largest-contour angle check. Placeholder until the ML model is trained on the correct/mistakes dataset.",
        "angle_tolerance_deg": angle_tolerance(),
        "outputs": ["PASS/FAIL", "confidence", "centre x/y", "angle_deg", "decision_time_ms"],
    }


@app.post("/predict")
async def predict(image: UploadFile = File(...), x_api_key: str | None = Header(default=None)):
    check_api_key(x_api_key)
    content = await image.read()
    if not content:
        raise HTTPException(status_code=400, detail="empty_image")
    try:
        result = predict_image(content, angle_tolerance_deg=angle_tolerance())
    except ValueError:
        raise HTTPException(status_code=400, detail="invalid_image") from None
    append_jsonl(data_dir() / "predictions.jsonl", {
        "time_utc": datetime.now(timezone.utc).isoformat(),
        "filename": image.filename,
        **result,
    })
    return result


@app.post("/feedback")
async def feedback(
    image: UploadFile = File(...),
    correct_label: str = Form(...),
    note: str = Form(default=""),
    x_api_key: str | None = Header(default=None),
):
    """Store a labelled example: correct moves vs mistakes.

    correct_label=pass  -> dataset/correct/
    correct_label=fail  -> dataset/mistakes/
    """
    check_api_key(x_api_key)
    label = correct_label.strip().lower()
    if label not in {"pass", "fail"}:
        raise HTTPException(status_code=422, detail="correct_label must be 'pass' or 'fail'")
    content = await image.read()
    if not content:
        raise HTTPException(status_code=400, detail="empty_image")

    folder_name = "correct" if label == "pass" else "mistakes"
    folder = dataset_dir() / folder_name
    folder.mkdir(parents=True, exist_ok=True)

    suffix = Path(image.filename or "image.jpg").suffix.lower()
    if suffix not in {".jpg", ".jpeg", ".png", ".bmp"}:
        suffix = ".jpg"
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
    safe_note = re.sub(r"[^A-Za-z0-9_-]+", "_", note.strip())[:40].strip("_")
    filename = f"{stamp}_{uuid.uuid4().hex[:8]}{('_' + safe_note) if safe_note else ''}{suffix}"
    target = folder / filename
    target.write_bytes(content)

    append_jsonl(dataset_dir() / "feedback.jsonl", {
        "time_utc": datetime.now(timezone.utc).isoformat(),
        "correct_label": label,
        "folder": folder_name,
        "filename": filename,
        "note": note,
        "original_filename": image.filename,
    })
    return {
        "saved": True,
        "correct_label": label,
        "path": f"dataset/{folder_name}/{filename}",
        "dataset_counts": {
            "correct": count_images(dataset_dir() / "correct"),
            "mistakes": count_images(dataset_dir() / "mistakes"),
        },
    }


@app.get("/stats")
def stats(x_api_key: str | None = Header(default=None)) -> dict:
    check_api_key(x_api_key)
    predictions = read_jsonl(data_dir() / "predictions.jsonl")
    total = len(predictions)
    passed = sum(1 for p in predictions if p.get("result") == "PASS")
    failed = total - passed
    return {
        "predictions_total": total,
        "pass_count": passed,
        "fail_count": failed,
        "pass_rate": round(passed / total, 4) if total else None,
        "feedback_correct": count_images(dataset_dir() / "correct"),
        "feedback_mistakes": count_images(dataset_dir() / "mistakes"),
    }


@app.get("/dataset/summary")
def dataset_summary(x_api_key: str | None = Header(default=None)) -> dict:
    check_api_key(x_api_key)
    feedback_records = read_jsonl(dataset_dir() / "feedback.jsonl")
    return {
        "correct_images": count_images(dataset_dir() / "correct"),
        "mistake_images": count_images(dataset_dir() / "mistakes"),
        "feedback_records": len(feedback_records),
        "folders": {"correct": "dataset/correct", "mistakes": "dataset/mistakes"},
        "ready_to_train_hint": "Collect at least 100 correct and 100 mistake images in varied positions/lighting before first training.",
    }


@app.exception_handler(HTTPException)
async def http_error_handler(_, exc: HTTPException):
    return JSONResponse(status_code=exc.status_code, content={"error": exc.detail})
