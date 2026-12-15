#!/usr/bin/env bash
# ==============================================================================
# M.I.N.E.R.S. Subterranean Search & Rescue Rover
# Production Raspberry Pi 5 & Hailo-8 AI HAT+ Provisioning & Setup Script
# Team: VK26-IITH-SM-0236
# ==============================================================================

set -e

echo "======================================================================"
echo "  M.I.N.E.R.S. RASPBERRY PI 5 & HAILO-8 SYSTEM INITIALIZATION"
echo "======================================================================"

if [ "$EUID" -ne 0 ]; then
  echo "[ERROR] Please run as root: sudo bash setup_pi.sh"
  exit 1
fi

ROVER_USER=${SUDO_USER:-$USER}
ROVER_HOME=$(eval echo "~$ROVER_USER")
PROJECT_DIR="$ROVER_HOME/rover_simulation"

echo "[1/6] Updating APT repositories and installing baseline packages..."
apt-get update
apt-get install -y \
  python3-pip \
  python3-venv \
  python3-dev \
  i2c-tools \
  libatlas-base-dev \
  git \
  cmake \
  build-essential \
  dkms \
  udev

echo "[2/6] Configuring Raspberry Pi 5 PCIe Gen 3 for Hailo-8 AI HAT+..."
CONFIG_TXT="/boot/firmware/config.txt"
if [ ! -f "$CONFIG_TXT" ]; then
  CONFIG_TXT="/boot/config.txt"
fi

if ! grep -q "dtparam=pciex1" "$CONFIG_TXT"; then
  echo "" >> "$CONFIG_TXT"
  echo "# Enable PCIe connector on Raspberry Pi 5" >> "$CONFIG_TXT"
  echo "dtparam=pciex1" >> "$CONFIG_TXT"
  echo "dtparam=pciex1_gen=3" >> "$CONFIG_TXT"
  echo "[PCIe] Added PCIe Gen 3 configuration to $CONFIG_TXT"
else
  echo "[PCIe] PCIe already configured in $CONFIG_TXT"
fi

echo "[3/6] Setting up hardware udev rules (RPLiDAR, IMU, HailoRT)..."
cat << 'EOF' > /etc/udev/rules.d/99-miners-rover.rules
# M.I.N.E.R.S. Rover Hardware Permissions
# 1. RPLiDAR A1 / YDLIDAR USB-Serial
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", SYMLINK+="rplidar"
KERNEL=="ttyUSB*", MODE:="0666", GROUP:="dialout"

# 2. I2C Bus for MPU-6050 / BNO055 & ADS1115
KERNEL=="i2c-[0-9]*", MODE:="0666", GROUP:="i2c"

# 3. Hailo-8 AI PCIe Accelerator
KERNEL=="hailo0", MODE:="0666", GROUP:="plugdev"
EOF

udevadm control --reload-rules && udevadm trigger
echo "[udev] Hardware rules installed and reloaded."

echo "[4/6] Creating Python virtual environment..."
VENV_DIR="$PROJECT_DIR/.venv"
if [ ! -d "$VENV_DIR" ]; then
  sudo -u "$ROVER_USER" python3 -m venv "$VENV_DIR"
fi

echo "[5/6] Installing Python runtime dependencies..."
sudo -u "$ROVER_USER" "$VENV_DIR/bin/pip" install --upgrade pip
sudo -u "$ROVER_USER" "$VENV_DIR/bin/pip" install \
  numpy \
  pyyaml \
  smbus2 \
  pyserial \
  RPi.GPIO

echo "[6/6] Installing and enabling systemd autonomy service..."
SYSTEMD_SRC="$PROJECT_DIR/raspberry_pi/systemd/miners_autonomy.service"
SYSTEMD_DEST="/etc/systemd/system/miners_autonomy.service"

if [ -f "$SYSTEMD_SRC" ]; then
  cp "$SYSTEMD_SRC" "$SYSTEMD_DEST"
  systemctl daemon-reload
  systemctl enable miners_autonomy.service
  echo "[systemd] miners_autonomy.service installed and enabled."
else
  echo "[Notice] systemd template not yet in source. Will create template."
fi

echo "======================================================================"
echo "  M.I.N.E.R.S. SETUP COMPLETE!"
echo "  Reboot recommended to activate PCIe Gen 3: sudo reboot"
echo "======================================================================"
