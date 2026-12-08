#!/usr/bin/env sh
# Copies the cross-compiled binary and config to the car.
# Override the target with: CAR_USER=me CAR_HOST=10.0.0.5 ./scripts/deploy_script.sh
set -e

CAR_USER="${CAR_USER:-f1tenth}"
CAR_HOST="${CAR_HOST:-192.168.1.1}"

scp build-arm/f1tenth "$CAR_USER@$CAR_HOST":/home/"$CAR_USER"/f1tenth
scp config/f1tenth_config.json "$CAR_USER@$CAR_HOST":/home/"$CAR_USER"/f1tenth_config.json

# ORB-SLAM3 vocabulary (slam/vocabulary), only copied once
VOCAB_URL="https://github.com/UZ-SLAMLab/ORB_SLAM3/raw/4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4/Vocabulary/ORBvoc.txt.tar.gz"
if ! ssh "$CAR_USER@$CAR_HOST" test -f /home/"$CAR_USER"/ORBvoc.txt; then
  echo "Installing ORBvoc.txt on the car"
  curl -sSL "$VOCAB_URL" -o /tmp/ORBvoc.txt.tar.gz
  scp /tmp/ORBvoc.txt.tar.gz "$CAR_USER@$CAR_HOST":/tmp/ORBvoc.txt.tar.gz
  ssh "$CAR_USER@$CAR_HOST" "tar -xzf /tmp/ORBvoc.txt.tar.gz -C /home/$CAR_USER && rm /tmp/ORBvoc.txt.tar.gz"
fi
