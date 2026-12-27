import io
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


@pytest.fixture()
def client(tmp_path, monkeypatch):
    monkeypatch.setenv("DATASET_DIR", str(tmp_path / "dataset"))
    monkeypatch.setenv("DATA_DIR", str(tmp_path / "data"))
    monkeypatch.delenv("ROBOT_API_KEY", raising=False)
    from app.main import app

    return TestClient(app)


def make_image(angle_deg: float) -> bytes:
    image = np.full((480, 640, 3), 255, dtype=np.uint8)
    box = cv2.boxPoints(((320, 240), (220, 90), angle_deg)).astype(np.int32)
    cv2.fillPoly(image, [box], (20, 20, 20))
    ok, encoded = cv2.imencode(".png", image)
    assert ok
    return encoded.tobytes()


def upload(data: bytes):
    return {"image": ("part.png", io.BytesIO(data), "image/png")}


def test_health_and_model_info(client):
    assert client.get("/health").json()["status"] == "ok"
    info = client.get("/model/info").json()
    assert info["model"] == "rule_based_v1"
    assert info["model_trained"] is False


def test_predict_pass_straight_part(client):
    response = client.post("/predict", files=upload(make_image(0)))
    assert response.status_code == 200
    body = response.json()
    assert body["result"] == "PASS"
    assert abs(body["angle_deg"]) <= 10
    assert body["centre"]["x_norm"] == pytest.approx(0.5, abs=0.05)
    assert body["decision_time_ms"] >= 0


def test_predict_fail_tilted_part(client):
    response = client.post("/predict", files=upload(make_image(35)))
    assert response.status_code == 200
    body = response.json()
    assert body["result"] == "FAIL"
    assert body["reason"] == "angle_out_of_tolerance"


def test_predict_blank_image_no_part(client):
    blank = np.full((480, 640, 3), 255, dtype=np.uint8)
    ok, encoded = cv2.imencode(".png", blank)
    assert ok
    response = client.post("/predict", files=upload(encoded.tobytes()))
    assert response.status_code == 200
    assert response.json()["result"] == "FAIL"
    assert response.json()["reason"] == "no_part_found"


def test_feedback_saves_correct_and_mistakes(client, tmp_path):
    r1 = client.post("/feedback", files=upload(make_image(0)),
                     data={"correct_label": "pass", "note": "good part"})
    assert r1.status_code == 200
    assert r1.json()["dataset_counts"] == {"correct": 1, "mistakes": 0}
    r2 = client.post("/feedback", files=upload(make_image(35)),
                     data={"correct_label": "fail", "note": "tilted"})
    assert r2.json()["dataset_counts"] == {"correct": 1, "mistakes": 1}
    assert (tmp_path / "dataset" / "feedback.jsonl").exists()
    summary = client.get("/dataset/summary").json()
    assert summary["correct_images"] == 1
    assert summary["mistake_images"] == 1


def test_stats_counts_predictions(client):
    client.post("/predict", files=upload(make_image(0)))
    client.post("/predict", files=upload(make_image(35)))
    stats = client.get("/stats").json()
    assert stats["predictions_total"] == 2
    assert stats["pass_count"] == 1
    assert stats["fail_count"] == 1
    assert stats["pass_rate"] == 0.5


def test_api_key_required_when_set(client, monkeypatch):
    monkeypatch.setenv("ROBOT_API_KEY", "test-key")
    assert client.get("/stats").status_code == 401
    assert client.get("/stats", headers={"X-API-Key": "test-key"}).status_code == 200
    assert client.get("/health").status_code == 200  # health stays open
