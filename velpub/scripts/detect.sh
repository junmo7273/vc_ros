#!/bin/bash
source ~/.bashrc
setconda
source activate unet

gnome-terminal -t "roslaunch" -- bash -c "roslaunch velpub detect_line.launch;exec bash;"
