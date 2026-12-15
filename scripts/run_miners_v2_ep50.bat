@echo off
cd /d "C:\Users\SUPER USER\Documents\miners"
"C:\Users\SUPER USER\AppData\Local\Programs\Python\Python311\python.exe" -u scripts\train_model1_yolo.py --data datasets\miners_model1_v2\miners_model1.yaml --weights runs\detect\miners_model1_v2_finetune\weights\best.pt --lr0 0.001 --epochs 20 --batch 16 --run-name miners_model1_v2_ep50 > train_model1_v2_ep50.log 2>&1
