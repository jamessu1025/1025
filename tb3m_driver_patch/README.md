# 加速版 turtlebot3_manipulation_hardware（第 2 版，✅ 實測成功版）

這是 ROBOTIS 官方 `turtlebot3_manipulation_hardware` 2.2.1 的修改版。
來源：https://github.com/ROBOTIS-GIT/turtlebot3_manipulation （branch `humble`，commit `814f140`），授權 Apache-2.0（見 `LICENSE`）。

✅ 狀態：第 2 版已在實車上測試成功（2026-11-29）：`/joint_states` 從 **4.5 Hz → 20 幾 Hz**，沒有崩潰。

第 1 版（把關節＋夾爪＋旗標合成一次 22 bytes 寫入）在實車上崩潰：先出現 `There is no status packet!`，接著 `stack smashing detected`。推測是 OpenCR 處理大封包太慢，回覆遲到後被下一次通訊誤收。**請勿使用第 1 版。** 第 2 版拿掉合併寫入，`opencr.cpp`／`opencr.hpp` 已還原成原廠。

## 為什麼原廠版慢
Pi 跟 OpenCR 每次通訊（一問一答）約 31 ms。原廠驅動每一輪控制固定通訊 7 次：

- 讀 1 次（整張控制表）
- 寫 6 次（心跳、輪子速度、4 關節目標、關節旗標、夾爪目標、夾爪旗標）

7 × 31 ms ≈ 0.22 s，所以 `/joint_states` 只有約 4.5 Hz（正常應該 100 Hz）。
已排除：電壓、CPU 負載、USB hub、OpenCR 韌體。

## 改法（只改「什麼時候送」，送的封包和原廠一樣）
1. 關節指令**有變才寫**（寫法跟原廠一樣：目標＋旗標 2 次）
2. 夾爪指令有變才寫
3. 輪子速度有變才寫；輪子在動時每 0.2 s 補送一次
4. 心跳最多每 0.1 s 一次
5. 讀取不變，每輪都讀

改過的地方都有 `[tb3m_ws patch]` 註解。單獨的差異檔：`tb3m_write_only_on_change.patch`。

實測：`/joint_states` 約 20 幾 Hz（原廠 4.5 Hz）。

## 在 Pi 上安裝
```
mkdir -p ~/tb3m_ws/src
cp -r turtlebot3_manipulation_hardware ~/tb3m_ws/src/
cd ~/tb3m_ws && source /opt/ros/humble/setup.bash
MAKEFLAGS=-j2 colcon build --packages-select turtlebot3_manipulation_hardware --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 使用
```
source /opt/ros/humble/setup.bash
source ~/tb3m_ws/install/setup.bash
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py
```
啟動 log 出現 `[tb3m_ws patched v2: write only on change]` 才是新版。
測速度：`ros2 topic hz /joint_states`

## 還原
不要 `source ~/tb3m_ws/install/setup.bash` 就是原廠版；要永久移除就刪掉 `~/tb3m_ws`。
