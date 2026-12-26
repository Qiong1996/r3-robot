#!/usr/bin/env bash
# Cai tu chay khi bat nguon. Chay: bash ~/r3_nav/system/install_autostart.sh
set -e
D=$HOME/r3_nav/system
chmod +x $D/r3_ros.sh $D/r3
[ -f $D/r3.env ] || printf "R3_MODE=nav\nR3_MAP=\nR3_AUTO_EXPLORE=1\n" > $D/r3.env
grep -q '^R3_MAP=' $D/r3.env || echo "R3_MAP=" >> $D/r3.env
grep -q '^R3_AUTO_EXPLORE=' $D/r3.env || echo "R3_AUTO_EXPLORE=1" >> $D/r3.env
grep -q '^R3_LIDAR=' $D/r3.env || echo "R3_LIDAR=none" >> $D/r3.env
sudo ln -sfn $D/r3 /usr/local/bin/r3
# UART2 cho con thu ELRS (GPIO4 = TX chan 7, GPIO5 = RX chan 29) -> /dev/ttyAMA2 (can khoi dong lai Pi 1 lan)
if ! grep -q "^dtoverlay=uart2-pi5" /boot/firmware/config.txt; then
  echo "dtoverlay=uart2-pi5" | sudo tee -a /boot/firmware/config.txt >/dev/null
  echo ">>> Da bat UART2 cho tay khien RC. KHOI DONG LAI Pi 1 lan (sudo reboot) de co /dev/ttyAMA2."
fi
mkdir -p $HOME/r3_xiaozhi && cp $HOME/r3_nav/xiaozhi/r3_mcp.py $HOME/r3_xiaozhi/ && echo "Da cap nhat lenh Xiaozhi (r3_mcp.py)"
[ -f $HOME/r3_xiaozhi/.env ] || echo "CANH BAO: chua co ~/r3_xiaozhi/.env (MCP_ENDPOINT) -> Xiaozhi se khong ket noi"
# Tat dich vu cu (neu co) dung UART truc tiep
sudo systemctl disable --now r3-xiaozhi 2>/dev/null || true
# File mau ghi user "micoair": doi thanh user dang cai
for s in r3-ros r3-xiaozhi; do sed "s#micoair#$USER#g" $D/$s.service | sudo tee /etc/systemd/system/$s.service >/dev/null; done
sudo systemctl daemon-reload
sudo systemctl enable r3-ros r3-xiaozhi
echo "Da cai. Tat het ROS dang chay tay (Ctrl+C) roi chay: r3 start"
echo "Web: http://$(hostname -I | awk '{print $1}'):8000"
