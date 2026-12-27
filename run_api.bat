@echo off
REM Vision / ML API - run with 64-bit Python from this folder.
set ROBOT_API_KEY=change-me
set ANGLE_TOLERANCE_DEG=10
python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
pause
