@echo off
cd /d "C:\Users\admin\Documents\miners"
echo [STEP 1] Preprocessing unified v2 dataset... > train_admin_v2.log
"C:\Users\admin\Documents\miners\rover_simulation\.venv\Scripts\python.exe" -u scripts\prepare_model1_dataset.py --base-dir "C:\Users\admin\Documents\miners" --out-dir "C:\Users\admin\Documents\miners\datasets\miners_model1_v2" --max-dslmf 6000 --max-bg 1200 >> train_admin_v2.log 2>&1
if errorlevel 1 (
    echo [ERROR] Preprocessing failed! >> train_admin_v2.log
    exit /b 1
)
echo [STEP 2] Starting fresh 80-epoch YOLOv8s training... >> train_admin_v2.log
"C:\Users\admin\Documents\miners\rover_simulation\.venv\Scripts\python.exe" -u scripts\train_model1_yolo.py --base-dir "C:\Users\admin\Documents\miners" --data datasets\miners_model1_v2\miners_model1.yaml --weights yolov8s.pt --lr0 0.01 --epochs 80 --batch 16 --run-name miners_model1_v2_fresh >> train_admin_v2.log 2>&1
