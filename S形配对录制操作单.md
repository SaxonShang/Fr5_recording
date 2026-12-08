# 新场景 S 形配对录制操作单

本次用 `sceneNew` 作为新场景名，两条均沿用 `verification` 的 `s_path`、相机设置和速度。正式录像分别为 `*_s_path_sceneNew-static` 和 `*_s_path_sceneNew-people`。场景换名时，两条命令使用同一个名字。

SSH 窗口用于检查状态、试听和传文件。`warmup` 与 `record` 均在 **Box 本机终端**逐条运行，由现场人员确认，手边留急停。有人经过的路线须在机械臂运动范围之外，两次同步摆动期间保持画面无人。

## 1. Box 对时、预热和演练

```bash
cd ~/ROBOT/fr5_verify
S="$HOME/ROBOT/sessions_verify"
latest() { find "$S" -maxdepth 1 -type d -name "????????_??????_$1" -printf '%f\n' | sort | tail -1; }
df -h ~
date -Is
sudo timedatectl set-ntp true
timedatectl status
```

本次检查时 Box 显示 1970 年。确认日期正确且 `System clock synchronized: yes` 后再继续。确认 WebApp 自动模式速度为 60%，关掉占用相机的预览程序。

```bash
sudo timedatectl set-ntp false
python3 -B run_session.py plan s_path
```

规划通过后，现场先确认新摆设、线缆和腕部全程留有空间。需要演练时逐条执行并观察，演练数据单独保存。开工预热 30 分钟。

```bash
python3 -B run_session.py record s_path --scale 0.2 --tag rehearsal
python3 -B run_session.py record s_path --scale 0.5 --tag rehearsal
python3 -B run_session.py record s_path --scale 1.0 --tag rehearsal
python3 -B run_session.py warmup s_path --minutes 30
```

## 2. 带板录制与快查

刚性固定标定板。以 S 点相机画面确认板在起点正前方约 1.2 m，有足够的标签全程可见。两条分别用于拟合和验收。

```bash
python3 -B run_session.py record s_path --tag board-fit
B1=$(latest s_path_board-fit)
printf '拟合录像 %s\n' "$B1"
python3 -B startup_checks.py camera "$S/$B1/save_data"
```

第一条采集检查通过后再录第二条。

```bash
python3 -B run_session.py record s_path --tag board-check
B2=$(latest s_path_board-check)
printf '验收录像 %s\n' "$B2"
python3 -B startup_checks.py camera "$S/$B2/save_data"
```

在笔记本的 Git Bash 中，从仓库根目录用上一节打印的完整目录名替换参数，快速检查图像错位。

```bash
./quick_lag_check.sh '<拟合录像完整目录名>' '<验收录像完整目录名>'
```

## 3. 笔记本拟合、验收，回传修正表

在笔记本 PowerShell 仓库根目录执行。替换下面两个目录名。用 SSD 拷贝也可以，保持相同的目录布局。

```powershell
$box = 'user@10.255.250.132'
$b1 = '<拟合录像完整目录名>'
$b2 = '<验收录像完整目录名>'
$boardRoot = Join-Path $PWD 'data/board_check'
$py = (Resolve-Path '../calibration/.venv/Scripts/python.exe').Path
scp -r "${box}:ROBOT/sessions_verify/$b1" "${box}:ROBOT/sessions_verify/$b2" $boardRoot
```

确认复制完成后执行下列 PowerShell 代码。只有独立验收通过才将新表上传。旧表先归档到 `data/board_check`，Box 上也留备份。

```powershell
$fit = Join-Path $boardRoot "$b1/save_data"
$check = Join-Path $boardRoot "$b2/save_data"
& $py -B scripts/frame_lag_check.py $fit $check --method flow
if ($LASTEXITCODE -ne 0) { throw '图像时序检查失败，先重录失败条' }
& $py -B scripts/end_pose_fit.py $fit $check
if ($LASTEXITCODE -ne 0) { throw '带板留一检验失败' }
Copy-Item scripts/waypoint_corrections.json (Join-Path $boardRoot "waypoint_corrections.before-$b1.json")
& $py -B scripts/end_pose_fit.py $fit --write
if ($LASTEXITCODE -ne 0) { throw '拟合写表失败' }
& $py -B scripts/fr5_groundtruth.py $check --handeye scripts/handeye_s003_result.json
if ($LASTEXITCODE -ne 0) { throw '验收条真值重算失败' }
& $py -B scripts/gt_board_check.py $check
if ($LASTEXITCODE -ne 0) { throw '带板验收未通过，暂缓正式录制' }
scp scripts/waypoint_corrections.json "${box}:ROBOT/fr5_verify/waypoint_corrections.incoming.json"
if ($LASTEXITCODE -ne 0) { throw '修正表传输失败' }
Get-FileHash scripts/waypoint_corrections.json -Algorithm SHA256
```

在 Box 上先核对待安装文件的 SHA256 与笔记本一致，再安装。

```bash
cd ~/ROBOT/fr5_verify
sha256sum waypoint_corrections.incoming.json
```

```bash
test -s waypoint_corrections.incoming.json &&
cp -p waypoint_corrections.json "waypoint_corrections.before-$(date +%Y%m%d_%H%M%S).json" &&
mv waypoint_corrections.incoming.json waypoint_corrections.json &&
sha256sum waypoint_corrections.json
```

## 4. 新场景的两条正式录像

移走板，拍照登记新场景。先录无人对照，检查通过后保持摆设、光照和相机设置，录有人条。两条与带板在同一天做完，带板到正式尽量控制在两小时内。

```bash
python3 -B run_session.py record s_path --scene sceneNew
N0=$(latest s_path_sceneNew-static)
printf '无人录像 %s\n' "$N0"
python3 -B startup_checks.py camera "$S/$N0/save_data"
```

如用笔记本出声，先在笔记本 PowerShell 启动监听器并留着窗口。

```powershell
& '../calibration/.venv/Scripts/python.exe' -B scripts/cue_listener.py --host user@10.255.250.132
```

在 Box 试听，三种提示都能听清，再由现场人员开始录制。短声准备，第 4 段三声提示经过，第 9 段两声提醒离场。

```bash
python3 -B run_session.py cue-test
python3 -B run_session.py record s_path --scene sceneNew --cue
N1=$(latest s_path_sceneNew-people)
printf '有人录像 %s\n' "$N1"
python3 -B startup_checks.py camera "$S/$N1/save_data"
python3 -B -m json.tool "$S/$N1/save_data/motion_log.json" | grep -A 20 '"cue_events"'
```

## 5. 正式数据检查、拷贝和收工

笔记本 Git Bash，先快查两条同步摆动。发生整帧错位或 IMU 间隔超过 10 ms 时，重录对应条件。

```bash
./quick_lag_check.sh '<无人录像完整目录名>' '<有人录像完整目录名>'
```

笔记本 PowerShell，复制完整数据到本次配对目录。也可走 SSD，带回两条录像和所用修正表。

```powershell
$n0 = '<无人录像完整目录名>'
$n1 = '<有人录像完整目录名>'
$pair = Join-Path $PWD 'data/recordings_dynamic_pair'
New-Item -ItemType Directory -Force $pair, "$pair/calib" | Out-Null
scp -r "${box}:ROBOT/sessions_verify/$n0" "${box}:ROBOT/sessions_verify/$n1" $pair
if ($LASTEXITCODE -ne 0) { throw '正式数据传输失败' }
scp "${box}:ROBOT/fr5_verify/waypoint_corrections.json" "$pair/calib/"
Copy-Item scripts/camera_s003_refit.yaml, scripts/camera_imu.yaml, data/recordings_holdout1/calib/SN49953548.conf "$pair/calib/"
& $py -B scripts/frame_lag_check.py "$pair/$n0/save_data" "$pair/$n1/save_data" --method flow
```

两条的 `frame_lag_report.json` 应为 `ok=true`、`frames_late=0` 且 `at_scan_edge=false`。检查 `groundtruth_report.json` 使用了 `waypoint_corrections.json`，并核对逐帧和高频真值的覆盖情况。从有人条的 `cue_events` 定位候选帧，用左目图像确认实际入画、出画帧。配对批次单独交付，原 `holdout1` 条件清单继续保留。

完整协议的收尾漂移检查是在 Box 补录一条 `board-end`。当天采集全部结束后恢复对时。

```bash
python3 -B run_session.py record s_path --tag board-end
sudo timedatectl set-ntp true
timedatectl status
```
