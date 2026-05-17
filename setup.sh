#!/bin/bash

# 1. Update and install system dependencies
echo "Installing system dependencies..."
sudo apt update
sudo apt install -y python3-numpy python3-opencv python3-simplejpeg python3-picamera2 libcamera-apps python3-venv

# 2. Create the virtual environment with system packages enabled
echo "Creating virtual environment..."
python3 -m venv --system-site-packages ~/env_capteurs

# 3. Activate and install pip requirements
echo "Installing pip requirements..."
source ~/env_capteurs/bin/activate
pip install -r requirements.txt

echo "Setup complete! Run 'source ~/env_capteurs/bin/activate' to start."

# Enable I2C interface
sudo raspi-config nonint do_i2c 0

# Set PYTHONPATH to include the current directory
export PYTHONPATH='$(pwd):$PYTHONPATH'