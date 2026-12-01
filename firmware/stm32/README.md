# STM32 現役工程封存（2026-12-01）

`program_full_speed` 是操作者於 2026-12-01 確認的車載燒錄版本。
這是既有工程的逐位元匯入，不是本次修改或重新編譯的韌體。

## 開啟與來源

- Keil 工程：`program_full_speed/project/SJRobot_center.uvprojx`。
- MCU：STM32F407VE。
- 工程指定工具鏈：ARMCC V5.06 update 6，build 750。
- 三軸 `ROS_CMD_*_GAIN` 均為 2.08。
- `VEL_TO_TG=15761`、`K_PARAM=0.207` 保持原值。
- HEX／AXF：`program_full_speed/project/Objects/`，現有檔案建置時間為 2026-11-10。
- 來源與產物清單：[source_manifest_2026-12-01.json](source_manifest_2026-12-01.json)。

匯入含 112 個來源／建置所需函式庫／既有產物，Keil `FilePath` 引用已確認存在。
所有匯入檔案與操作者目錄逐位元相同；原始非 UTF-8 註解與特殊換行沒有轉碼。
第三方授權文件另外附於 `licenses/`，原始程式內的著作權與授權標頭保留。

未上傳可重建的 `.o/.crf`、Listings、個人 Keil 視窗設定等；含這些檔案的完整原目錄，
以及其他三份歷史工程，另保存在私密 `stm32_engineering.tar.gz`。

## 驗證邊界

- 有操作者對現役工程的確認與既有 HEX／AXF 雜湊。
- 本次沒有執行 Keil 編譯、讀回 MCU flash 或燒錄。
- 沒有聲稱已有可在任意 Keil 版本重建出相同 HEX 的結果。
- 沒有加入 MPU6050 驅動，沒有修改取樣、命令或馬達控制。
- 正式硬體燒錄需由操作者確認版本與供電；匯入檔案本身不會部署到 MCU。

## 第三方元件

CMSIS／DSP 與 STM32 Standard Peripheral Library 保留 ARM／ST 原始授權，
不是將這些元件重新授予同一份專案授權。隨附 `licenses/` 文件與來源檔標頭一併適用。
此倉庫不包含 Keil 編譯器安裝程式、商業授權或授權金鑰。
