# 2026-12-01 版本盤點與還原備份

本次目的為補齊 Git 原始碼之外的還原資產，並建立穩定版本交接點。沒有修改導航／配送／電源／語意的執行邏輯，沒有啟動節點、驅動車輛、升級套件或燒錄 STM32。

## 版本與範圍

- 實際運作程式基準：`5783aa94290b373caf5dd518956eba091ee4bda7`。
- 盤點時 Pi、本機及 GitHub main 相同；Pi 與本機車端倉庫乾淨。
- Pi 外部 `camera_ros`、`rf2o_laser_odometry` 與 `dependencies.repos` 固定版本一致，沒有未提交變更。
- 核心 `6.8.0-1060-raspi`，HailoRT／PCIe driver／Python HailoRT 為 `4.24.0`。
- 相機手動編譯來源、已安裝 `/usr/local`、Hailo 安裝資產與 Python 環境另作私密備份。
- 備份開始前未發現執行中的 ROS 車輛程序；沒有為了備份停止使用者程序。
- 這是**檔案級還原包，不是 SD 卡逐磁區映像**，也未做新卡裸機還原演練。

程式說明見 [完整技術紀錄](FlowCharge_technical_record_2026-12-01.md)。各封存的大小、雜湊及來源提交見 [備份公開索引](recovery-2026-12-01/inventory_public.json)；STM32 見 [工程及韌體索引](recovery-2026-12-01/stm32_inventory_public.json)。下載後校驗見 [本機驗證回條](recovery-2026-12-01/verification_receipt.json)。這些公開索引不包含認證內容。

## 封存分工

| 封存 | 保存內容 |
|---|---|
| `workspace.tar.gz` | 完整當期 `dev_ws`，含 source、外部套件、Git、build／install 及當時工作區檔案 |
| `system_boot_drivers.tar.gz` | 開機分割區檔案、1060 kernel／initrd／modules、headers／driver source、udev、systemd、更新政策、apt 來源及相關系統設定 |
| `manual_runtime_assets.tar.gz` | 手動編譯來源、`/usr/local`、使用者 Python 套件、Hailo DEB／wheel、下載與模型資產 |
| `private_configuration.tar.gz` | shell 啟動設定、robot.env、SSH、VNC、使用者服務／自啟動與 RViz 設定 |
| `application_state.tar.gz` | 當期應用狀態；SQLite 經 backup API 建立一致性快照並做 integrity_check |
| `latest_test_recording.tar.gz` | 最新測試完整資料夾，保留原始 bag、設定與效能資料 |
| `stm32_engineering.tar.gz` | 現役 `program_full_speed` 與三份相關歷史工程，含 HEX／AXF 及 Keil 工程 |

私密封存存放在 Pi `/home/kj0921/backups/recovery_20261201/` 及操作者本機 `raspberry_pi_backups/20261201_recovery/`。STM32 原始封存由本機產生，不假裝其原本就在 Pi 上。本機另保存逐檔清單與整包校驗；目錄限制目前使用者與 SYSTEM 存取，並排除 Git。

GitHub 保存 ROS 原始碼、現役 STM32 工程與 HEX／AXF、模型、正式地圖、這份說明、完整技術紀錄與不含機密的索引。**不將上述私密封存、token、SSH 私鑰、VNC 密碼、Wi-Fi 設定或任務資料庫上傳 GitHub／Release。**

## STM32 正式版本

使用者於 2026-12-01 確認現役工程是 `program_full_speed`，不再沿用不存在的 `program_test_beta_new` 路徑。

- 目標：STM32F407VE。
- 工程編譯器設定：ARMCC V5.06 update 6（build 750）。
- `ROS_CMD_VX_GAIN`、`ROS_CMD_VY_GAIN`、`ROS_CMD_W_GAIN`：皆 2.08。
- 現有 HEX／AXF 檔案建置時間：2026-11-10。
- HEX SHA256：`a56ec98328dd4668bfb0ebf7d5a541ccb6dfb9f55fad53a6894bdf7931e9b615`。
- 本次保存現有產物，沒有用目前電腦重新建置，也沒有讀回 flash；不能把使用者確認與硬體逐位元比對混為一談。

現役工程、所需既有函式庫與 HEX／AXF 另匯入 [firmware/stm32](../firmware/stm32/README.md)，保留原始位元組及第三方授權資訊。GitHub 匯入 112 個檔案，未上傳可重建編譯中間檔；完整四份工程的 860 個檔案均另作私密封存。這是工程封存，不改任何 ROS／MCU 行為。

## 還原順序

### 1. 先驗證備份

本機 `SHA256SUMS.local.txt` 包含實際下載封存及索引的 SHA256。Pi 的 `SHA256SUMS.txt` 對應 Pi 端檔案。先檢查校驗，再解包到隔離暫存目錄；不要直接對執行中根目錄整包覆蓋。

各 `.files.json` 保存封存內檔案的大小、SHA256、連結及權限資訊；壓縮包經完整讀取驗證。本機另以逐檔雜湊比對確認下載後內容可讀。

### 2. 重建相容基礎環境

新卡先準備相容 Ubuntu 24.04 aarch64／ROS 2 Jazzy。依私密 inventory 的套件版本與 hold 紀錄還原，而非不分版本地執行整機升級。

保持 `6.8.0-1060-raspi` 與對應 Hailo driver／module 配對；保留 boot、initrd 與 modules 不代表已替新系統註冊相同 dpkg 套件。若要更換硬體、核心或 OS，須重新確認驅動建置與套件管理一致性，不能只拷貝某一個 `.ko` 就宣稱完成。

### 3. 還原自編譯環境

使用已保存的 HailoRT 4.24.0 runtime／PCIe driver DEB 及 cp312 aarch64 wheel，配合相機來源提交及既有 `/usr/local` 安裝紀錄。先核對 `/dev/hailo0`、相機可列舉、Python 可 import，無需一開始就跑整車。

私密 inventory 記錄 dpkg、pip、DKMS、systemd 與 git 版本；它是可重建證據，不是經過完整乾淨主機驗證的通用一鍵安裝器。

### 4. 還原 source 與編譯

GitHub 版本可恢復專案 source，再依 `dependencies.repos` 取得兩個外部套件。完整 workspace 封存另保留當時實際內容，供來源核對及原主機同路徑復原。

若更換帳號、路徑、ABI 或系統版本，重建 build／install；不要把舊 symlink-install 當作可任意搬移的獨立二進位。

### 5. 還原設定與機密

逐項確認 udev、開機／更新政策、shell alias、VNC 服務及 ROS Domain／FastDDS 設定。此包保存的是實際當時狀態，不會把 disabled 的單元自行改成 enabled。

`robot.env`、SSH 與 VNC 設定只從私密包恢復，保持原擁有者及限制權限。全新主機的 SSH 身分、網路設定與舊主機可能衝突，先確認用途再套用；不要公開貼出內容。

### 6. 恢復應用狀態前先對帳

SQLite 經 `PRAGMA integrity_check` 通過才納入；配送 journal 若當時不存在，索引不宣稱有未完成任務檔。舊定位快取不能跨 boot／換圖直接當可信初始位置。

恢復 task／outbox 後必須與雲端對帳，不應為了解鎖而清空資料庫，也不能因備份曾有 pending event 就重複實體租還。整包保留可恢復證據，不代表每個歷史狀態都應在新主機直接啟用。

### 7. 最後才做受控實車驗證

先唯讀檢查 source／install、TF、感測與健康狀態；軟體測試使用獨立 Domain，勿向實車播放含速度／訂單的 bag。實車移動、馬達供電及空間確認需由操作者配合；本次備份工作沒有執行這一階段。

## 未包含或未驗證的範圍

- 沒有關機取出 SD 卡製作逐磁區映像，因此不能稱為可直接燒回的新卡映像。
- 沒有新卡裸機還原／重新建置演練。
- 雲端 VM SSH／Oracle wallet 尚無可用登入交接，雲端伺服器與資料庫不是此包的備份範圍。
- 沒有讀回 STM32 flash，亦未驗證本機 HEX 與硬體 flash 逐位元相同。
- 僅額外封存最新一輪測試，不重新複製所有舊 rosbag；歷史原始資料依既有私密封存與校驗索引保存。

## 後續維護

修改車載程式後正常提交 Git；修改 kernel／driver、相機建置、硬體設定或 STM32 燒錄版本後另更新還原資產。最新技術紀錄與公開索引在 repo 內，私密備份應再保有另一個離線儲存副本。

將來有新卡／讀卡機及停機窗口時，再製作並驗證離線 SD 映像，才補足直接整卡恢復與裸機演練的缺口。
