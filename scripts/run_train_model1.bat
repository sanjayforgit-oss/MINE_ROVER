@echo off
cd /d "C:\Users\SUPER USER\Documents\miners"
"C:\Users\SUPER USER\AppData\Local\Programs\Python\Python311\python.exe" -u scripts\train_model1_yolo.py --batch 16 --epochs 80 > train_model1.log 2>&1
