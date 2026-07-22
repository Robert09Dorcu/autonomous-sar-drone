#!/bin/bash

cleanup() {
    echo "Misiune incheiata. Oprire noduri..."
    rm -f VICTIMA_GASITA.txt
    kill $(jobs -p) 2>/dev/null
    exit
}

trap cleanup SIGINT

echo "=== MISIUNE S&R ==="
rm -f VICTIMA_GASITA.txt

# Misiunea porneste prima
echo "[1/2] Pornire misiune..."
python3 fly_mission.py &
MISSION_PID=$!

# YOLO porneste dupa 8s cand drona e deja conectata
sleep 8
echo "[2/2] Pornire YOLO..."
python3 yolo_node.py 2>/dev/null &

# Asteapta misiunea
wait $MISSION_PID
cleanup
