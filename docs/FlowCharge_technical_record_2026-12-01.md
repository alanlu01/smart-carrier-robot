# FlowCharge 完整專案技術紀錄

> 用途：提供新對話、專題答辯、程式維護與測試分析使用。文件同時說明技術原理、專案實作及實測限制；不需先讀完歷史對話。
>
> 整理日期：2026-12-01，時間均以臺灣時間（Asia/Taipei）解讀。
>
> 車載程式基準：`alanlu01/smart-carrier-robot`，提交 **`5783aa94290b373caf5dd518956eba091ee4bda7`**（2026-11-30）。2026-12-01 GitHub main 已唯讀核對為此提交；當日稍早取得的樹莓派版本也相同。製作文件時再次 SSH 補查逾時，因此不宣稱此刻又完成一次車載線上驗證。
>
> 這份文件只新增紀錄，沒有改動、部署或啟動任何機器人程式。後續新對話若只問技術細節，應先解釋，不要自行修改系統。

## 使用方式與證據分級

新對話可直接提供本檔，並附上問題，例如：「請依技術紀錄第 8 章，解釋為什麼車輛會進入 SUSPECT。」若後續程式更新，應先核對 Git 提交，再引用門檻，不能把本檔永遠視為最新執行設定。

本文使用四種語意：

| 標示 | 代表什麼 |
|---|---|
| 現行實作／設定 | 已由指定提交的程式或設定檔核對 |
| 實測 | 有 rosbag、日誌、分析報告或使用者確認支持，僅適用該次條件 |
| 歷史 | 過去存在的設計、故障或校正，不能直接套用為目前狀況 |
| 規劃／待確認 | 尚未啟用、未整合，或缺乏實車驗證 |

證據優先順序是：**該次實際載入參數與版本快照 → 對應版本程式 → 該次 rosbag／日誌 → 當期部署文件 → 歷史對話與舊手冊**。YAML、launch 動態覆寫與 shell 啟動參數必須一起看。類別的預設值不一定是實際執行值。

另一份「智慧能源配送機器人_FlowCharge_完整專題暨交接紀錄.md」保留了大量歷史過程，但版本整理至 11 月上旬；其中半速時期速度、舊定位流程與舊地圖敘述，不能取代本檔現況。

## 目錄

1. [專案與功能現況](#project)
2. [主機、硬體與供電](#hardware)
3. [整體架構與責任分工](#architecture)
4. [ROS 2 基礎與座標系](#ros)
5. [啟動、關閉、建圖與地圖切換](#operations)
6. [底盤通訊、里程計與校正](#chassis)
7. [AMCL 是什麼，在本專題做什麼](#amcl)
8. [何時會重新定位：定位管理器完整說明](#localization)
9. [Nav2、規劃器、MPPI 與專用 BT](#navigation)
10. [進出站、精確停靠與通道受阻](#station)
11. [視覺辨識、語意減速與玻璃](#vision)
12. [INA3221、槽位與電池模型](#power)
13. [訂單、排程、實體取還與可靠回報](#delivery)
14. [人流分析、待機與低電量返航](#idle)
15. [網頁、雲端 API 與權限](#cloud)
16. [跨機通訊、效能與日誌](#performance)
17. [錄製、分析、量化與資料管理](#recording)
18. [最新實測結果與已知限制](#evidence)
19. [排查表與後續工作](#troubleshooting)
20. [關鍵原始碼、設定與文件索引](#source-index)
21. [常見技術問題與術語表](#faq)

<a id="project"></a>
## 1. 專案與功能現況

FlowCharge 是室內行動電源共享與配送服務系統。使用者透過網頁選擇服務點及租借／歸還，雲端建立任務；機器人接單、安排路線、導航到站，再依指定槽位的電流狀態確認實體取還，最後回報結果。無任務時可待機，並依設定前往觀察點旋轉分析人流方向。

它不是單純把 Nav2 的「到達目標」直接當作「服務完成」。核心差異在於：配送狀態機、槽位證據、雲端冪等回報、定位安全管理及進出站控制，均在標準導航之外另行處理。

| 功能 | 2026-12-01 現況 |
|---|---|
| 網頁租借／歸還、雲端任務與車端整合 | 已實作，近期持續實測 |
| 最多三筆任務的批次領取、庫存模擬與排序 | 已實作；不必等滿三筆才出發 |
| 實體取還、錯槽提醒、30 秒警告／60 秒失敗 | 已實作 |
| 結果落盤、離線重送、事件去重、取消對帳 | 已實作；不代表斷網時網頁可即時更新 |
| 固定開機位置、自動全域重新定位 | 已實作，仍受地形、感測與輪式里程誤差限制 |
| 第一輪失敗後，安全橫移及第二輪全域定位 | 已實作；安全檢查可拒絕，並非保證一定移動或轉圈 |
| 小幅擺頭重新定位、定位後車頭回正 | 目前停用；不要沿用早期左擺／右擺說法 |
| 進出站專用控制器、速度與 BT | 已實作；不是每站無條件橫移 |
| 視覺人員語意減速、雷達安全停車、玻璃虛擬點 | 已實作；辨識及距離關聯有已知限制 |
| 閒置人流分析、三個待機點選擇 | 已啟用；結果是方向性需求指標，不是精準人數統計 |
| 低電量停止接單與返航程式 | 程式已備妥，**真實電壓觸發仍停用** |
| 自動充電、紙箱基站精密入庫、ArUco 導引 | 尚未完成；目前原點僅是假想回家點 |
| MPU6050／IMU 融合 | 尚未整合，預定另案處理 |
| 真正 LLM 客服與語音代下單 | 尚未整合；目前網頁客服含規則式回覆 |
| 旅遊資訊推薦與知識互動頁 | 網頁已有相關模組；不是車載導航或 LLM 能力 |

<a id="hardware"></a>
## 2. 主機、硬體與供電

### 2.1 運算與開發環境

| 項目 | 紀錄 |
|---|---|
| 車載電腦 | Raspberry Pi 5，aarch64 |
| 作業系統 | Ubuntu 24.04，ROS 2 Jazzy |
| 穩定核心基準 | `6.8.0-1060-raspi`；曾因 Hailo 相容性回退並限制更新 |
| 車端帳號與最近 IP | `kj0921@172.20.10.7`；手機熱點位址可能變動 |
| ROS 工作區 | `/home/kj0921/dev_ws` |
| 車端專案 | `/home/kj0921/dev_ws/src/smart-carrier-robot` |
| 主要本機工作區 | `C:\Users\user\Documents\ChatGPT\smart_delivery_robot` |
| 視覺化端 | VMware Ubuntu，使用者 `georgehuang`，工作區 `~/dev_ws` |
| 跨機 ROS Domain | 正常操作採 `ROS_DOMAIN_ID=30` |
| 遠端操作 | SSH、TigerVNC；開機 VNC 連線曾另行處理 |

Hailo 與 Raspberry Pi Camera V3 的 Ubuntu 支援曾依穩定組合手動編譯／安裝。不能把「套件較新」直接當成可升級依據，也不能因看到某份新版官方範例，就推定目前驅動可直接替換。

### 2.2 機構與感測

| 元件 | 用途及限制 |
|---|---|
| 四輪麥克納姆底盤 | 可前後、橫移、原地旋轉；滑移使純輪式定位長期漂移 |
| STM32 OpenRF4 | 接收三軸速度命令、輪速控制、編碼器回授；不是雲端 API 客戶端 |
| RPLidar | 二維平面距離量測；看不到未穿過掃描高度的低矮／懸空物體，玻璃可能穿透或反射 |
| Camera V3 + Hailo AI HAT+ | 物件類別及影像方向；單眼辨識框本身不提供可靠公尺距離 |
| INA3221 三通道 | 量測充電支路電壓與電流；據此估槽位狀態及充電功率 |
| MPU6050 | 板上硬體存在，現行 ROS 定位尚未使用其量測 |

實車輪子直徑 **8 cm**，URDF 顯示半徑 **0.04 m**。輪軸及雷達安裝高度並未因修正輪子顯示尺寸而連帶變更。URDF 車體視覺外形、Nav2 footprint、安全停止區、雷達自車遮罩是四個不同用途的幾何模型。

URDF 的 `base_link` 位於 `base_footprint` 上方 0.080 m；`laser` 相對 `base_link` 為 `(0.150,-0.025,0.345)`，yaw 約 π，反裝方向已寫在 TF。因此模型中的雷達離地為約 0.425 m；0.345 m 是相對 base_link 的高度，不應直接當離地高度。實際機構若變動，仍需重新量測核對。

### 2.3 供電來源必須分清楚

近期方便測試的接法是：**大電池供底盤與樹莓派，小電池供行充快充模組**。使用者計畫正式改成大電池與底盤共用、經 INA3221 供快充模組，小電池改供樹莓派；尚未有足夠證據確認已完成改接。

充電支路概念：電池 DC → WAGO 接頭 → INA3221 量測支路 → 個別快充降壓模組 → USB Type-C → 行動電源。

所以目前 INA3221 量到的母線電壓，不能直接宣稱就是底盤主電池電壓。過去小電池 BMS 停止放電時，車子仍可能有動力，而行充槽感測／充電已失效。這也是實際返航觸發尚未啟用的原因。

大電池規格為 21700、3 串 3 並、單顆 4500 mAh，名義容量約 **13.5 Ah（3S 電壓）**。電芯放電曲線與實際可用容量未知；電壓式 SOC 只能作粗略估計，不能據此宣稱準確剩餘續航或單顆行充百分比。

<a id="architecture"></a>
## 3. 整體架構與責任分工

```mermaid
flowchart TD
  U[使用者手機網頁] -->|HTTPS 下單與查詢| API[FastAPI 雲端 API]
  ADM[管理後台] --> API
  API <--> DB[Oracle Autonomous Database]
  BR[Pi：smart_carrier_api bridge] <-->|領取、心跳、進度、結果| API
  BR <-->|ROS 訂單／事件／ACK| DEL[Pi：Delivery 狀態機與排程]
  DEL --> STA[進出站／人流／待機協調]
  STA --> NAV[Nav2：規劃、控制、BT]
  LM[定位管理器] -->|可行駛許可與恢復| NAV
  LID[雷達及過濾] --> AMCL[AMCL 定位]
  ODOM[輪式 odom] --> AMCL
  AMCL --> LM
  NAV --> FUS[碰撞監測後的語意／定位安全融合]
  VIS[Camera + Hailo] --> FUS
  FUS --> TX[獨立串口寫入與 watchdog]
  TX --> MCU[STM32 馬達控制]
  MCU --> RX[獨立串口讀取]
  RX --> ODOM
  INA[INA3221] --> DEL
  VM[VM：RViz] -.顯示 map／TF／scan／模型.-> NAV
```

Pi 負責硬體、TF、里程計、定位、導航、語意、配送與 API bridge。VM 的 `display.launch.py` **只啟動 RViz**；正常情況不在 VM 再開雷達、SLAM、AMCL、Nav2 或第二個 robot_state_publisher。

雲端負責任務與資料一致性，車端負責當下運動安全及實體動作確認。網頁按下取消，不代表馬達已物理停止；車端仍須完成安全取消與確認，再回報相應狀態。

### 3.1 ROS 套件分工

| 套件 | 主要責任 |
|---|---|
| `vm_robot_model` | URDF、robot_state_publisher、硬體 bringup 與 RViz launch |
| `smart_delivery_core` | 串口、odom、定位管理、Delivery、排程、站點、人流、記錄工具設定 |
| `smart_station_controller` | C++ 站點控制器、導航 policy BT 節點、帶阻塞記憶的規劃器 |
| `hailo_vision` | HEF 推論、語意資料格式、雷達距離關聯、融合減速、玻璃點雲 |
| `power_monitor` | INA3221 讀取、重試、去抖、槽位分類與電池估測 |
| `smart_carrier_api` | **車端 ROS bridge**：HTTP、claim、持久化佇列、進度與結果重送 |
| `rplidar_ros`、`camera_ros` 等 | 硬體驅動；部分來源另有版本固定 |

`smart_carrier_api` ROS 套件與 GitHub `smart-carrier-api` 雲端倉庫不是同一份程式。套件有安裝也不等於正在啟用，例如 rf2o 的存在不能證明目前用雷達里程計取代輪式 odom。

<a id="ros"></a>
## 4. ROS 2 基礎與座標系

### 4.1 常見名詞

| 名詞 | 在本專題的例子 |
|---|---|
| Node 節點 | `localization_manager`、`semantic_node`、`ina3221_node` |
| Topic 主題 | `/scan_filtered` 持續送掃描；`/power_status` 送槽位資料 |
| Service 服務 | AMCL 的 no-motion 更新、全域重新定位、生命週期查詢 |
| Action 動作 | `NavigateToPose`、`Spin`：有目標、進度、結果並可取消 |
| Parameter 參數 | 速度上限、定位標準差、逾時與濾波窗口 |
| Launch | 啟動多個節點並組合參數、環境與 remapping |
| QoS | 訊息可靠性、佇列深度、晚加入者是否收到既有資料等 |
| Lifecycle | Nav2 的 configure／activate／deactivate／cleanup 等生命週期 |

座標採公尺；角度參數通常採弧度。`π rad = 180°`，`0.1 rad ≈ 5.73°`。車體座標慣例為 x 向前、y 向左、z 向上，正 yaw 為逆時針。影像左右符號不一定相同，必須依程式轉換。

### 4.2 TF 是什麼

TF 是「某個時間點，各座標系之間的位置與方向轉換」。它讓雷達看到的點能從雷達座標換成車體、odom 或地圖座標。TF 不只是畫一條固定連線，也包含歷史時間；最新 TF 存在，不代表它可以套用在三秒前的 scan。

```text
map
 └─ odom                     AMCL 提供全域校正
     └─ base_footprint        輪式里程計經 odom_transport 對外發布
         └─ base_link         URDF 固定變換
             ├─ chassis／各輪
             ├─ laser        URDF 雷達位置與反裝方向
             └─ 其他模型座標
```

`map` 用來表示場域中的穩定位置；`odom` 強調短時間連續，會累積漂移。AMCL 透過調整 `map → odom` 修正全域位置，而非把輪式 odom 的積分歷史全部重寫。這種責任分工符合 Nav2 的座標設計。[官方座標說明](https://docs.nav2.org/rolling/getting_started/navigation_concepts/state_estimation/)

建圖時 `map → odom` 改由 SLAM Toolbox 負責，因此不應同時讓 AMCL 也發布同一條轉換。RViz 建議 Fixed Frame 使用 `map`；`no frame`、`cannot transform` 可能是 TF 缺失、資料太舊、時鐘不同步或跨機通訊問題，不能只憑訊息斷言地圖錯誤。

### 4.3 四種位置不可混淆

1. **實車真實位置**：以地面標記、外部量測或影像觀察。
2. **odom 位置**：編碼器輪速積分結果。
3. **AMCL 地圖位置**：在靜態地圖上估計的位置。
4. **指定目標位置**：訂單站點、待機點、分析點等。

「RViz 地圖與雷達吻合」是支持證據，但不保證物理位置一定正確；相似走廊可能在錯誤位置也吻合。「odom 顯示轉一圈」也不等於實車恰好轉 360°。

<a id="operations"></a>
## 5. 啟動、關閉、建圖與地圖切換

### 5.1 啟動角色及順序

各個 `start_*` 是主機 shell 設定／包裝，**不是 ROS 2 內建指令**。下表依已知部署分工及現行 launch 記錄；若要精確知道某台主機的 alias，請當場執行 `type start_all start_nav start_ai start_delivery start_api gen_map map_teleop`，不要直接覆寫 `.bashrc`。

| 車端入口 | 作用 |
|---|---|
| `start_all` | `vm_robot_model/smart_bringup.launch.py`：雷達、過濾、模型 TF、串口收發、輪式 odom 與 odom_transport |
| `start_ai` | `smart_delivery_core/ai_launch.py`：相機、semantic、fusion、INA3221 |
| `start_nav` | `smart_delivery_core/navigation.launch.py`：map_server、AMCL、Nav2、定位管理與導航健康監看 |
| `start_api` | 車端 API bridge；需既有環境變數與機器人 token |
| `start_delivery` | 配送狀態機、任務排程、站點與閒置協調 |
| VM `display.launch.py` | RViz 顯示；不啟動車端硬體與定位 |

正常先讓硬體、語意與導航就緒，再啟動配送及 API 工作流。不同部署的包裝可能已合併啟動部分功能，應先看 `ros2 node list`，避免重複執行。配送啟動有 Nav2、定位、槽位及 API 同步等待，終端暫停不一定是程式死鎖。

手動開新終端時常用：

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/dev_ws/install/setup.bash"
export ROS_DOMAIN_ID=30
```

VM 顯示：

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/dev_ws/install/setup.bash"
export ROS_DOMAIN_ID=30
ros2 launch vm_robot_model display.launch.py
```

`description.launch.py` 啟動 robot_state_publisher，提供 URDF 及固定 TF；`display.launch.py` 只顯示。Pi 的 `start_all` 已包含 description，正常不用在 VM 再啟動一份。

### 5.2 目前地圖與座標

`navigation.launch.py` 預設地圖是套件 share 下的 **`maps/3F_NEW.yaml`**。套件來源位置：`/home/kj0921/dev_ws/src/smart-carrier-robot/packages/smart_delivery_core/maps/3F_NEW.yaml`。

`.bashrc` 中的 `map:=...` 可以覆蓋 launch 預設。因此「目前到底用哪張」要看當次 launch 參數、map_server 參數與 recorder 快照，不能只看檔名是否存在。若只有改 source、沒有建置或執行仍使用舊 install，可能載入舊圖。

`3F_NEW.yaml` 的 resolution 為 0.05 m/pixel，origin 為 `[-20.805,-24.351,0]`，image 指向 `3F_NEW.pgm`。YAML origin 是影像格網相對 map 的位置，不是車子開機位置；占用門檻 0.65、自由門檻 0.196，也不是定位 score 門檻。

明確指定地圖的 launch 範例（不要在舊 start_nav 執行中重複啟動）：

```bash
CORE_SHARE="$(ros2 pkg prefix smart_delivery_core)/share/smart_delivery_core"
ros2 launch smart_delivery_core navigation.launch.py \
  map:="$CORE_SHARE/maps/3F_NEW.yaml" \
  params_file:="$CORE_SHARE/config/my_nav2_params.yaml"
```

`map:=~/...` 這種寫法曾造成 `~` 沒有展開；請用 `$HOME` 或絕對路徑。不要只為了換地圖改用上游 bringup 而漏掉本專案定位與安全節點。

啟用的人流／返航座標設定綁定地圖 YAML SHA256 及地圖占用資料指紋。換圖不能只換路徑，還要重測相關座標與更新驗證資訊。雲端服務點與車端待機點分開維護，改圖不會自動把所有座標轉換。

目前車端固定點（`optional_idle_features.yaml`）：

| 名稱 | x | y | yaw | 用途 |
|---|---:|---:|---:|---|
| CYCU EE | 2.0 | 5.18 | 0 | 待機 |
| 座位燈 | 1.4 | -5.3 | 0 | 待機 |
| 座位 | 6.6 | -0.3 | π | 待機，車頭 180° |
| 人流觀察點 | 0.5 | 3.5 | 0 | 到達後旋轉觀察 |
| HOME | 0 | 0 | 0 | 假想返航點；自動電壓觸發停用 |

**服務點**由後台／雲端任務攜帶座標；歷史曾有右樓梯口、左樓梯口、電機系多次改座標，不應把對話中某一次數值硬寫成當前雲端真值。當次應以 task payload、`/order`、管理後台資料核對。

### 5.3 建圖及保存

建圖分工：Pi 跑 `start_all`、`gen_map`、`map_teleop`；VM 的建圖顯示入口仍只跑 RViz。**不要同時跑 start_nav／AMCL 與 SLAM Toolbox。** 建圖出發位置決定新圖原點；慢速移動並做閉環可降低錯位。

在 Pi 另一終端保存新名稱：

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/dev_ws/install/setup.bash"
MAP_BASE="$HOME/dev_ws/src/smart-carrier-robot/packages/smart_delivery_core/maps/new_candidate"
ros2 run nav2_map_server map_saver_cli -f "$MAP_BASE" \
  --ros-args -p save_map_timeout:=10.0 -p map_subscribe_transient_local:=true
```

會建立 `new_candidate.pgm` 與 `new_candidate.yaml`；改 `MAP_BASE` 最後一段即可自訂名稱。若要保留未來續掃用的 SLAM pose graph，另存：

```bash
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$MAP_BASE'}"
```

PGM/YAML 足以供靜態地圖導航，不等於完整 SLAM 狀態。先用候選名稱，不要直接覆蓋正式地圖。保存後仍須檢查尺度、牆線、閉環及服務／待機座標。

### 5.4 關閉與離線導航測試

正常使用各終端 Ctrl+C，先結束配送與任務、確認停車，再關閉導航／硬體；錄製也用 Ctrl+C 正常落盤。Ctrl+Z 是暫停程序，可能留下仍存活的 ROS 節點或未完成的 bag，不能當作正常關閉。

Delivery 正常退出會處理自己持有的動作及停車確認；不應把「kill 程序」當作可靠取消雲端任務的方法。若曾異常退出，需看 action status、車端 journal 與 outbox，不能直接刪資料庫解鎖。

`smart_delivery_backup` 是保留的離線快速導航測試入口；它不是目前完整雲端任務、持久化、實體取還與重送流程的等價替代。執行入口可用 `ros2 pkg executables smart_delivery_core` 查證，避免只複製 Python 檔但未安裝 console entry。

<a id="chassis"></a>
## 6. 底盤通訊、里程計與校正

### 6.1 正常速度鏈

```text
Nav2 controller／behavior
  → /cmd_vel_nav
  → velocity_smoother
  → /cmd_vel_smoothed
  → collision_monitor
  → /cmd_vel
  → fusion_node（人員、語意新鮮度、定位、站點暫停等限制）
  → /chassis_cmd_vel
  → cmd_vel_to_serial 的獨立 TX worker
  → /dev/stm32，115200 baud
  → STM32：$CMD,vx,vy,wz#
```

以上是正常導航鏈；不能在 `/chassis_cmd_vel` 直接發速度，再宣稱有測到完整導航安全功能。`map_teleop` 曾設計直接送底盤 topic，適合有人看守的建圖／底盤量測，會繞過前段導航與融合處理。

現行串口不是把 `serial.write()` 放在會被網路 publish 拖住的同一條 ROS callback。I/O owner 使用獨立程序、最新值 mailbox、有界緩衝與診斷 relay，讓網路／rosout 壓力盡量不阻塞實際讀寫。

### 6.2 回授鏈與原子四輪資料

```text
STM32 四輪 RT 文字
  → serial_to_ros 獨立 RX worker
  → 四輪完整組、session、sequence、原始收件時間
  → /chassis/wheel_sample
  → mecanum_odom_real
  → /chassis/odom_local
  → odom_transport
  → 公開 /odom 與 odom → base_footprint TF
```

`/stm32_data` 保留原始診斷用途；不能把分散的四行任意拼接成「同一時刻的四輪」。新 session 或舊序號不能沿用上一連線的停車證據。公開 `/odom` 頻率也不等於新的編碼器採樣頻率。

STM32 回授沒有真正 MCU 採樣時間戳，車端只能保守使用接收完整組時刻。若 RX 未觀察超過 **0.65 秒**，或 USB 緩衝過多，會丟棄積壓 bytes 並重新確認，避免把舊回授標成「現在新資料」。

### 6.3 主要 watchdog

| 層級 | 現行規則摘要 |
|---|---|
| STM32 韌體 | 使用者確認最後速度命令僅維持約 0.5 秒；逾時停止 |
| Pi TX | 命令收件／來源年齡須在 0.25 秒內；新連線須有新鮮四輪停妥證據才 armed |
| Pi TX 迴圈 | I/O gap 超過 0.25 秒等條件會 disarm；零命令定期重送 |
| 輪式 odom | 四輪狀態逾時 0.80 秒；停止用舊輪速積分，速度歸零並回報失效 |
| odom 積分 | 最大 integration dt 0.20 秒，避免恢復 callback 後一次大幅補積分 |
| 定位／導航 | 另檢查 odom、scan、TF、Nav2 健康；不能只看到 `/odom` 有訊息便判正常 |

TX watchdog、odom watchdog、STM32 watchdog 各保護不同故障路徑。將其全部放寬，不會修好硬體鬆動、CPU 排程延遲或 DDS 堵塞。

### 6.4 麥克納姆里程計

核心為四輪角速度轉車體速度，再將車體速度依目前 yaw 積分到 odom。專案輪序及正負號依接線處理；概念式如下：

```text
vx  = R/4 × (wFL + wFR + wRL + wRR)
vy  = R/4 × (-wFL + wFR + wRL - wRR)
wz  = R/[4(Lx+Ly)] × (-wFL + wFR - wRL + wRR) × yaw_ratio
```

現行 `mecanum_odom_real.py` 仍保留實測成對尺度：`wheel_radius=0.08`、`rt_to_rad_s=0.000389`、`yaw_ratio=1.0`，幾何半距 `Lx=0.106`、`Ly=0.101`。實體輪半徑 0.04 不代表可直接把這裡 0.08 改半；兩者與 MCU RT 單位、命令尺度、倍頻／時間窗及校正共同作用。

歷史讀碼：MCU 使用 `VEL_TO_TG=15761`，搭配舊回授尺度乘積 `15761 × 0.08 × 0.000389 ≈ 0.4905`，是研究「半速」問題的重要線索。後續使用者已燒錄三軸增益均 **2.08** 的版本，實際速度恢復後才相應降低導航上限。這是歷史校正紀錄，不是本次重新讀回 MCU flash 的證明。

2026-12-01 備份盤點更新：舊 `program_test_beta_new` 路徑已不存在；目前工程為 `C:\Users\user\Desktop\Mecanu Project\OpenRF4\2.examples\move_4ultrasonic\program_full_speed`，使用者已確認這就是現役燒錄版本。工程三軸增益皆 2.08，Keil 設定為 STM32F407VE／ARMCC V5.06 update 6 build 750；現有 HEX 建置時間為 11/10，SHA256 為 `a56ec98328dd4668bfb0ebf7d5a541ccb6dfb9f55fad53a6894bdf7931e9b615`。完整工程、HEX／AXF 已列入本次私密封存；沒有讀回 MCU flash，也沒有重新編譯或燒錄。板子燒錄版本、Windows 資料夾及 GitHub 車端版本仍是獨立版本來源。

現役來源、所需函式庫、Keil 工程與既有 HEX／AXF 同時補入車端倉庫的 `firmware/stm32/`，保留原始編碼、換行、著作權及授權文件；不包含可重建中間檔與個人 IDE 設定。該目錄由 12/1 還原紀錄版本新增，不在前述 5783aa9 執行程式基準內。車載 ROS 邏輯與 MCU flash 均未因封存而變動。

### 6.5 旋轉過頭與未來 IMU

過去實測前進 1 m 約 102 cm；旋轉多次結果差異大，曾有左轉 349／365°、右轉 372／378°。量測方式含方向線及固定位置手機指南針，仍受磁場、摩擦、煞停尾段與滑移影響。不能據少數樣本反推出唯一正確 yaw_ratio。

「實車多轉」與「odom 多算」修正方向不同。若將 odom yaw 放大，控制器可能較早認定角度已足；但會影響 AMCL 預測及所有導航。應分開測命令、回授、地面角度與停轉尾段，不能只修 RViz 外觀。

MPU6050 未來可提供角速度，改善短時間 yaw 預測與輪滑時的可觀測性，但仍需 STM32 驅動、時間戳、校正、量測品質、通訊欄位與 Pi 融合設計；不能直接保證消除漂移。單純 MPU6050 沒有磁力計，不會天然提供長期不漂的絕對朝向。

<a id="amcl"></a>
## 7. AMCL 是什麼，在本專題做什麼

### 7.1 基本原理

AMCL 是 **Adaptive Monte Carlo Localization，自適應蒙地卡羅定位**。本專題把它用於「已經有地圖，根據輪式移動與雷達，估計車輛在地圖中的位置及方向」。它不負責訂單、避障決策或行充判斷。[Nav2 AMCL 官方文件](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/others/configuring_amcl/)

粒子可理解成多個候選 `(x, y, yaw)`：

1. 依 odom 移動預測每個候選的新位置，並加入不確定性。
2. 比較該候選下雷達與地圖的相容程度，更新權重。
3. 重抽樣，保留較可信的候選；依分布調整粒子數。
4. 輸出估計位姿與 covariance，並更新 `map → odom`。

這是原理摘要；專案判斷「允許配送」還有下一章的自訂管理層，不能直接把 AMCL 有發 pose 等同已通過安全驗證。

### 7.2 現行 AMCL 重要設定

| 參數 | 值 | 意義 |
|---|---:|---|
| `robot_model_type` | `nav2_amcl::OmniMotionModel` | 全向底盤移動模型 |
| `laser_model_type` | `likelihood_field` | 以掃描端點與地圖障礙距離計算量測相容性 |
| `scan_topic` | `scan_filtered` | 用自車遮罩後雷達 |
| `min_particles / max_particles` | 500 / 2000 | 粒子數上下限 |
| `max_beams` | 60 | 每次更新的抽樣雷達束上限，不是雷達只有 60 束 |
| `update_min_d / update_min_a` | 0.05 m / 0.05 rad | 移動更新門檻 |
| `alpha1…alpha5` | 皆 0.8 | odom 運動模型噪聲；不是「可信度 80%」 |
| `sigma_hit` | 0.2 | 量測模型尺度 |
| `transform_tolerance` | 1.0 s | TF 發布容許；不是准許所有感測延遲一秒 |
| `do_beamskip` | false | 雖有 beamskip 數值設定，未啟用不代表正在跳束 |
| `save_pose_rate` | 0.5 Hz | AMCL 自身保存相關頻率，不是自訂同次開機快取全部邏輯 |

`laser_max_range=100` 是模型參數，不能把硬體雷達有效距離擴成 100 m。硬體回波、驅動掃描及實際有效距離仍是限制。

### 7.3 covariance 如何量化

`/amcl_pose` 含 6×6 covariance，專案取：

```text
xy_std  = sqrt(max(0, covariance[0], covariance[7]))
yaw_std = sqrt(max(0, covariance[35]))
```

即 x/y 兩軸較大的標準差與 yaw 標準差。現行健康門檻為 `xy_std ≤ 0.25 m` 且 `yaw_std ≤ 0.17 rad`（約 9.74°）；嚴重門檻為 `xy_std ≥ 0.50 m` **或** `yaw_std ≥ 0.45 rad`（約 25.78°）。中間區不是自動永久通行，也不是一律立即全域定位。

covariance 表示估計分布的不確定性，**不是距離真實位置的誤差**。分布集中在錯誤候選也可能 covariance 小；多個合理候選尚未淘汰時，即使當下畫面看似對齊，covariance 仍可能大。

### 7.4 為什麼雷達重合但信心不足

例如長走廊在多個位置都有近似牆線，或桌椅排列重複；某個顯示 pose 能讓多數端點對上，但 AMCL 仍保留其他解釋。反過來，AMCL 可能很有信心，卻因被搬到相似區域而定位在錯處。

因此本專題同時看 covariance、獨立地圖吻合度、資料新鮮度、odom 一致性、穩定樣本，以及全域定位後的射線幾何。不能只用一個分數解釋全部定位問題。

`/particle_cloud` 可作粒子分布觀察／錄製，但現行自訂管理器沒有新增以 particle_cloud 分群作主要判定的流程；有錄 topic 不代表該次一定有訊息，也不代表不用該 topic 的 AMCL 就沒有粒子。

<a id="localization"></a>
## 8. 何時會重新定位：定位管理器完整說明

### 8.1 主要狀態與責任

`localization_manager` 是本專題自訂節點，監看 AMCL、scan、odom、TF、底盤回授及導航健康，發布 `/localization/state`、`/localization/ready`、速度限制與恢復租約。

```mermaid
flowchart TD
  BOOT[UNINITIALIZED／WAITING_FOR_SENSORS] --> V[VERIFYING 初始位置驗證]
  V --> OK[LOCALIZED 可供導航]
  OK --> P[短暫波動：受限觀察或停車交叉驗證]
  P --> OK
  P --> S[SUSPECT 停車、刷新、等待獨立證據]
  S --> OK
  S --> G[第一輪全域重新定位及自旋]
  V --> G
  G --> OK
  G --> GUARD[第一輪失敗：第二輪安全檢查]
  GUARD --> SIDE[可安全橫移：左右擇一最多 30 cm]
  SIDE --> G2[第二輪全域定位及自旋]
  GUARD --> G2
  G2 --> OK
  GUARD --> M[MANUAL_REQUIRED]
  G2 --> M
  M -->|人工初始位置或可驗證的管線恢復| V
```

另有資料管線停止／復原分支，並不一律直接進上述自旋流程。程式仍保留 `RECOVERING_LOCAL` 等相容狀態，但現在 `enable_small_sweep=false`，不是先左 20°、右 40°再左 40°。

### 8.2 初始位置與同次開機保護

設定的正常開機姿態為 **`(0,0,0)`**，初始 xy 標準差 0.25 m、yaw 標準差 0.26 rad。播送之前要有地圖、AMCL 訂閱者、雷達及 odom TF；之後還要驗證 AMCL 收斂。

可信位置快取為 `~/.local/state/smart-carrier/localization_pose.json`，綁定 Linux boot ID 與地圖內容身分，最長使用年齡 3600 秒。核心原則：

- 新開機：可依既定擺放假設使用原點，但車子必須真的擺對。
- 同次開機重啟程式：優先用近期可信位置；不無條件跳回原點。
- 同次開機缺乏有效可信位置：要求人工確認，避免車已在別處卻被當作原點。
- 換圖、快取過期或內容不符：不能直接沿用舊位置。

把車搬回原點不會自動通知軟體。必要時由 RViz 給正確 2D Pose Estimate；`startup_pose_mode=configured` 是明確操作選項，不能日常無條件用來掩蓋未知位置。

### 8.3 自訂地圖吻合度怎麼算

這個 score 不是 AMCL posterior，也不是將整張 RViz 畫面做影像相似度。程式大致如下：

1. 用 scan **原始 header 時刻**查 `map ← laser` TF。
2. 從有效有限距離中抽取最多 60 束；定位評分忽略小於 0.60 m 的近回波。
3. 將端點換到靜態地圖，檢查周圍 2 格鄰域是否有占用牆格。
4. 以符合端點的比例形成原始分數；不足有效證據則不形成可靠分數。
5. 保留最多 5 個分數，以至少 3 份的滑動中位數降低單幀干擾。

現行至少 10 束有效端點，角向覆蓋門檻涉及 12 扇區中的至少 4 區。`score=0.35` 只表示這個端點檢查的命中程度，不能解讀為「定位正確率 35%」。

| 評分門檻 | 目前值 |
|---|---:|
| 一般最低門檻 | 0.30 |
| 恢復／驗證門檻 | 0.35，且 raw 與平滑值都要符合 |
| 嚴重低分 | ≤0.20 |
| 評分週期 | 約 1 秒 |
| 分數新鮮判定 | 需在約 2 個評分週期內 |
| 分數 unknown 持續寬限 | 5 秒，再結合其他條件判斷 |

近距離人員小於 0.60 m 被略過，**只限定位 score**；Nav2／collision_monitor 仍會把近物體當避障證據，不是忽略近處的人。

### 8.4 觸發疑慮與恢復的情況

| 情況 | 目前處理概念 |
|---|---|
| AMCL covariance 短暫嚴重升高 | 若有近期可信 anchor、來源正常且 odom 一致，可先停車交叉驗證；不是直接容許繼續走 |
| 地圖分數輕度下降，AMCL 健康 | 可限時降速觀察，超過預算才升級 |
| 移動中地圖持續 degraded／critical | 進 SUSPECT，證據未恢復才全域定位 |
| 靜止時單次低分 | 不只憑一張低分立刻自旋；有持續失配看門機制 |
| 實際停穩後 AMCL 累積移動／轉向不合理 | 即使是多次小跳累積，也可能觸發恢復 |
| 四輪回授、Nav2 服務、scan／TF 管線中斷 | 安全停車並重新驗證資料管線；缺資料本身不能靠轉圈解決 |
| 人工給初始位置 | 清理／刷新相應驗證證據，重新 VERIFYING；不是立即無條件 ready |

與外力相關的設定有 `pose_jump_distance=0.40 m`、`pose_jump_angle≈25°`、`external_move_distance=0.25 m`、`external_move_angle≈20°`；實際判斷結合是否有命令、odom 是否移動、停穩 anchor 與時間順序，不能說「搬超過 25 cm 必定馬上被發現」。抬車時輪子不轉，odom 看不到平移；需等 scan／AMCL 形成不一致。

### 8.5 輕度降速觀察與短暫信心驗證

**Mild map observation** 只在 AMCL 健康、原始及過濾 scan 約 0.30 秒內、odom 約 0.25 秒內、AMCL 約 1 秒內、TF 等證據正常時，對輕度地圖退化給約 **50% 速度**的有限窗口。累積最多約 **3 秒／0.4 m／3 個新地圖樣本**，任一預算耗盡即不再放行，不能用一直收到低分重啟窗口。

**CovarianceProbe** 是另一個機制：最多約 3 秒的停止觀察，最近可信 anchor 年齡最多 3 秒；位姿相對 odom 殘差須在約 0.15 m／0.12 rad 內，需兩筆獨立健康 AMCL 等條件才恢復。該過程可以保留 action goal，但融合端輸出零速度。

還有停車後有限 8 秒的強證據恢復，以及靜止地圖持續失配監看（預設 10 秒、至少 5 個新樣本）。目的分別是減少不必要全域重置與避免「很有信心但定位錯處」。這些不是將定位健康標準永久降低。

### 8.6 等待時間與資料逾時

| 項目 | 執行設定／意義 |
|---|---|
| scan timeout | 2 秒，另有 1 秒 grace；區分 raw 與 filtered |
| odom timeout | 1 秒，底層另有 0.8 秒四輪 watchdog |
| AMCL pose timeout | 8 秒；靜止時另有 no-motion 刷新與 2 秒寬限 |
| no-motion 更新 | 靜止時約每 3 秒；驗證期約 1 秒 |
| 一般穩定確認 | 6 個合格樣本；獨立 map score 時刻才前進計數 |
| 短暫感測恢復 | 特定嚴格條件下 2 個樣本；不是所有恢復都改 2 筆 |
| SUSPECT hold／max／promising max | 5／12／30 秒；依嚴重性、是否正收斂而不同 |
| 初始驗證 | 25 秒；符合新鮮、靜止且改善條件可到 40 秒 |
| 全域定位後一般等待 | 12 秒；地圖已好、covariance 待收斂可延長至 30 秒 |
| 收斂進步額外窗口 | 符合條件可到 40 秒；另有高分且近收斂的有限 grace 分支 |
| 第一輪失敗後安全等待 | 原始 wall-clock 上限 8 秒，不因新 callback 無限延長 |

這些時間不是簡單相加得到固定「定位耗時」。部分時計只累計可用新鮮觀測，感測中斷另走有界管線等待；實際需依 `recovery_step`、狀態及原因分析。近收斂 grace 也不等於免除原本健康、穩定與幾何條件。

### 8.7 全域定位、自旋、橫移與第二輪

第一輪透過 AMCL 全域重新初始化服務擴展候選，再使用受管控的完整自旋收集多方位觀測。自旋目標約 `2π`，時間 allowance 35 秒；Nav2 Spin 最大角速度 **0.6 rad/s**，與普通導航最大 0.8 rad/s 不同。

第一輪未通過時，在停止且資料新鮮下，評估左右橫移的掃掠路徑。現行距離 **0.30 m**、速度 **0.15 m/s**，與早期討論 0.25 m/s 不同。可安全移動才選一側；不是兩邊都移，也不是靠錯誤 map pose 盲走。若橫移不可用但原地旋轉安全，仍可做第二輪原地全域定位。

橫移採短期雷達、odom、完整車體掃掠、租約、取消及停妥證據；融合端只允許授權恢復動作。橫移後還要重新收集證據，第二次旋轉可能因安全或資料條件被拒絕。**「有二次定位程式」不代表每次一定先橫移再轉一圈。**

現行最多兩輪全域恢復，避免無限自旋。`restore_heading_after_recovery=false`，定位成功後不要求回到搬車前或自旋前的車頭角。停止尾段仍有獨立 odom 角度與命令消散處理，不能混同「恢復原車頭」。

### 8.8 全域候選的額外幾何檢查

`global_pose_gate.py` 除端點命中，還沿雷達射線檢查是否矛盾：若候選認為射線穿過地圖中的實牆才到遠處回波，就不合理。現行採有界計算（最多約 60 束、每條最多 512 格），至少 20 束；參考條件包括端點命中 ≥0.55、矛盾比例 ≤0.30、至少 6 個支持扇區，且來源時間新鮮。

這是防止相似位置錯誤接受的交叉檢查，不是另一個精準機率估計器。它也說明了為什麼「畫面看起來對上、普通 score 超過 0.35」仍可能要求人工介入。

### 8.9 雷達視野不足究竟是什麼

安全移動需要證據支持整個車體將經過的區域，不能把「沒有回波」全部當成自由空間。可能原因包括：

- `NaN`、無效量測、超出量測範圍，或特定方向連續缺束。
- 車體遮罩移除自車回波後留下未知方向；遮罩不是保證其後方空間安全。
- 桌椅／人造成遮擋，遠處自由空間無法由遮擋後方量測證明。
- 玻璃、黑色／反光材質、過近物體、雷達硬體特性。
- scan、TF、odom 不同步或來源年齡不合格，即使 RViz 最新畫面看似完整。

不同保護有不同證據門檻：定位 score、原地旋轉安全、橫移掃掠安全不是同一個「視野百分比」。恢復旋轉可有限使用 odom 對齊的近期 scan 聯集，但不會憑空補距離；raw 與 filtered 分別檢查，最近障礙不能被較舊清空資料洗掉。

現行恢復短期 fallback 有 current 有限覆蓋約 0.73、聯集約 0.75～0.80、最大未知弧 20°等條件；這只是其中一層，不能單靠放寬單一百分比保證可轉。人在附近可以讓旋轉停下，但不能據此一律把所有定位下降歸咎於人。

<a id="navigation"></a>
## 9. Nav2、規劃器、MPPI 與專用 BT

### 9.1 Nav2 分工

Global planner 計算地圖上的路徑；local controller 依目前姿態、局部障礙與目標產生速度；costmap 整合靜態地圖、雷達與玻璃點；BT 管理規劃、追蹤及有限恢復。規劃器說有路，不代表控制器能在現有 footprint、轉向空間與安全區下順利通過。

目前預設 **組合式 Nav2**：`component_container_isolated` 承載各元件。此處 isolated 是 container 的 executor 形式，不等於每個 Nav2 節點都拆成獨立 OS 程序。曾做過 standalone 對照，後因通訊與負載問題回到 composition。

專案另對元件／MPPI 動態函式庫生命週期做 preload 保護，處理曾出現的 unload／callback 風險。這是特定部署的穩定性措施；不能隨意移除，也不能把所有弱網異常都說成此處造成。

### 9.2 規劃器不是 A*

基礎 YAML 有 NavFn `use_astar=false`；launch 透過 `station_parameters()` 額外注入 **`GuardedGridBased`**。配送 policy 可選擇帶有通道檢查與近期阻塞記憶的 Dijkstra 規劃。只讀基礎 YAML 會漏掉動態新增 plugin。

設計目的：某窄路反覆規劃看似可行，實際卻過不了時，對阻塞片段建立暫時繞行成本，避免一直選同一近路。近期失敗記憶涉及約 0.55 m 區域、樣本間距至少 0.20 m、最多 32 點，首次約 45 秒、重複可延至 180 秒；目標切換可保留，生命週期重設會清掉。**不修改正式 PGM，也不把臨時障礙永久寫入靜態地圖。**

A* 只是搜尋策略替換，不能直接解決 footprint、窄路或局部控制不可通行；目前不能向外宣稱已改用 A*。

### 9.3 普通導航速度與 MPPI

MPPI 是採樣式預測控制：評估多組短期速度軌跡，綜合障礙、路徑、目標與動作偏好，選出較低代價命令。它不是單純讓車頭追著路徑上的下一點轉。

| 項目 | 現行一般導航 |
|---|---:|
| Controller 頻率 | 5 Hz |
| 模型 | Omni |
| 軌跡採樣 | batch_size 1000、time_steps 20、model_dt 0.2 s |
| 前後速度上限 | ±0.30 m/s |
| 橫移速度上限 | ±0.15 m/s |
| 角速度上限 | 0.80 rad/s |
| 加速度上限 x／y／yaw | 0.5／0.3／0.8 |
| 減速度 x／y | -0.8／-0.6 m/s² |
| velocity_smoother | 20 Hz，OPEN_LOOP；yaw 減速度下限 -1.5 rad/s² |
| MPPI 視覺化 | false；少了候選軌跡顯示，不停用控制算法 |
| 一般 goal checker | xy 0.10 m、yaw 0.10 rad |
| Progress checker | 0.10 m 或 0.15 rad 的進展，允許 15 秒 |

這些是上限，不是保證行駛速度。Fusion、定位降速、collision_monitor、進出站 profile、路徑曲率及加減速會再限制輸出。一般導航保留原本較偏向前行的設定，不為提升橫移比例而全面改調。

TwirlingCritic 已存在，用代價降低不必要旋轉；它不是車頭在任何情況都鎖定同一方向，也不能保證零 S 型。提高它仍要與 path、goal、避障 critics 平衡。

### 9.4 Costmap 與碰撞監測

| 項目 | 現行基準 |
|---|---|
| footprint | 長 0.44 m、寬 0.32 m，頂點約 `(±0.22, ±0.16)` |
| local costmap | 4×4 m rolling window、0.05 m 格網，更新 5 Hz、發布 2 Hz |
| global costmap | 更新／發布約 1 Hz |
| inflation | 半徑 1.0 m、cost_scaling_factor 2.0 |
| MPPI CostCritic | `consider_footprint=true` |
| 障礙來源 | `scan_filtered` 及 `visual_glass`，分別由對應層整合 |

Inflation 是代價衰減範圍，**不等於離牆 1 m 內一律不能進**。實際致命碰撞、inscribed 區與較高代價必須區分；也不能為了讓窄路看起來好走就直接縮小真實 footprint。

collision_monitor 在規劃後另做近距離防護，含 approach 及速度方向選擇的停止區。基礎 YAML 的矩形會被 `station_nav_profile.py` 動態改成 holonomic velocity polygon，依速度、方向及轉動選輪廓；不是同時開很多獨立雷達消費者。

### 9.5 專用導航 BT

普通配送 BT 為 `smart_delivery_navigate.xml`：路徑重規劃約 1 Hz，planner／controller 局部錯誤可清相應 costmap，有限重試並等待。**不內建任意 Spin／BackUp 救援**，因定位自救由 localization_manager 統一掌控，避免多個流程同時動車。

站點另有 `station_x/y`、`station_exit_x/y`、`station_align` BT，配合專用控制器與 goal checker。導航 policy 帶有精確目標 stamp，BT 必須取得匹配 policy；舊站點設定不能套用到新目標。這也避免舊 callback 交接時錯用控制器。

### 9.6 導航健康恢復

Delivery 會區分「路徑失敗」、「定位暫停」、「資料還沒同步」及「Nav2 生命週期失效」。針對合格故障，先取消並確認新鮮四輪停車證據，再做導航層有限 RESET → STARTUP → active 驗證；不是無條件重啟整車，也不一定重置 AMCL／map。

現行 action recovery 包含各階段期限，總預算約 85 秒，Delivery 等待上限相應較長（約 105 秒）。RPC 逾時不盲目反向發第二個命令，防止 lifecycle 重疊。啟動租約也會拒絕重複 `start_nav`。

<a id="station"></a>
## 10. 進出站、精確停靠與通道受阻

### 10.1 為何另外做站點控制

普通導航會在接近目標時轉向、兼顧 costmap 代價；靠牆或座椅旁可能缺乏原地旋轉空間。專案因此讓遠距離行進維持普通導航，必要時在接近站點後選擇對正、低速直行或橫移進出，而不是全程套窄通道限制。

目前不要求每次都分兩段、每次都橫移。是否採普通到站、準備位置、對正或軸向進出，依實際幾何、通道證據及既有狀態選擇；早期「人在遠端就被目的地檢查擋住」等問題已有多次修正。

站點 XY 速度合成上限約 **0.15 m/s**，接近末端可降至約 **0.06 m/s**。站點轉角一般限制約 0.15 rad/s，專用對正約 0.20 rad/s；不是普通導航最大 0.8 rad/s 的原地急轉。

### 10.2 到站證明

Nav2 action succeeded 之外，還有位置／角度、速度、資料新鮮及原服務點一致性檢查。XY 站點 checker 約 0.04 m，外層仍保留原始服務點約 0.10 m／0.10 rad 的到達判定。可微調候選點最多約 5 cm，但不能把偏移後目標當成無限放寬原站點。

對正專用 StoppedGoalChecker 約 xy 0.05 m、yaw 0.06 rad，需低速／停止條件。這些是不同階段，不能只拿其中 4 cm 對外宣稱整車保證 4 cm 精度。

### 10.3 body、margin、unknown 的差別

| 類型 | 代表什麼 | 處理原則 |
|---|---|---|
| body | 車體／必須安全通過的區域實際碰撞 | 停止／取消，不套 margin 寬限硬走 |
| margin | 外加餘裕區暫時被占用 | 可短暫保持同一 goal、輸出零速度等待新證據 |
| unknown | 缺資料、地圖／轉換無法證明安全 | 不當成已清空自由空間 |

**目前 margin 等待上限為 5 秒**。恢復需車已停妥，且在最後阻塞圖之後收到 **兩張不同、更新時間戳的 clear costmap**。重送同一張圖不能當兩筆；中間再阻塞會重設清空證據，但不無限重設原等待期限。

等待期間保留同一導航目標及原階段 deadline，不必每一幀取消再送。body、unknown、資料過期及人工取消仍遵守原安全處理。5 秒不是整個進出站可任意延長的總豁免。

### 10.4 如何分析「實際沒障礙卻通道受阻」

不要只看終端一句文字。看 `/delivery/station_state.margin_diagnostics` 的第一個／最後一個 blocker、格點、世界座標、所屬層、costmap stamp、clear 次數與等待時間，並比對 raw／filtered scan、靜態圖及視覺點。

若 `static_clear=false`，可能是餘裕掃到靜態牆／固定桌椅，不宜直接歸因殘影。若圖已 clear 但同一 stamp 重送，需等新獨立圖；若語意安全停車先觸發，則要看 `/semantic/pipeline_health`，不能把後來的站點等待當唯一根因。

<a id="vision"></a>
## 11. 視覺辨識、語意減速與玻璃

### 11.1 影像與模型路徑

Camera V3 → `/camera_node/image_raw` → semantic_node → Hailo HEF → bbox／類別／角度／信心 → `/vision/semantic_info` → fusion_node 配對雷達 → 減速與玻璃點。

現行相機 capture 設定 **640×360、15 FPS**；推論輸入透過 resize 成 **640×640**，後處理再映射回原影像尺寸。水平視角常數 **67.5°**，用框中心估水平角。此為線性近似，不是完整相機標定投影。

訂閱保留最新影格，避免排隊處理舊畫面。實際 FPS 受相機、CPU 前後處理、Hailo、圖像發布及整車負載影響；不能因 Hailo 有加速器就保證全系統 30 FPS。當前明確選擇不提高到 30，降低硬體負擔。

模型類別：Person、Cart、Stroller、Wheelchair、Wheelchair_Person、Basket、Trash_Can、Sign、Chair、Table、Glass。一般候選信心門檻 0.5，Glass 另要求至少約 0.80；NMS IoU 門檻 0.45。

### 11.2 雷達距離如何關聯到人

目前不是單眼直接預測距離，而是在影像框對應角度窗內找雷達有效回波。現行既有決策以大於 **0.35 m 的有效範圍中第二近值**等規則關聯，並有歷史／樣本檢查。大框可能包含旁邊或前方椅子，導致「遠人配到近椅子」。

2026-11-30 新增診斷：bbox 寬度比例、實際選中雷達角與中心偏移、多個距離群、候選群中心支持、歷史長度等；**標記 `diagnostic_only=true`，沒有把 shadow 候選改成煞停依據**。不能把新增診斷說成已修好所有人椅混配。

### 11.3 減速、煞停與過期保護

人員風險規則的主要距離基準為約 **1.5 m 減至半速、0.6 m 停車**，結合既有近期距離樣本（至少 5 筆等）及清除 hold 約 0.5 秒。實際狀態要看 effective multiplier，不應僅憑 planner 繞開人就說語意煞車已作用。

| 時間保護 | 設定摘要 |
|---|---|
| semantic soft timeout | 0.80 秒，舊資料不再當新辨識，限速約 50% |
| semantic hard-stop timeout | 2 秒，持續失效停車 |
| 恢復新鮮度 | 0.40 秒級條件，配合重新有效資料 |
| camera／scan 最大時間差 | 0.20 秒 |
| scan history | 約 1 秒 |
| scan 配對偶發 miss grace | 0.60 秒 |

時間戳、收件時間及重複影格都要檢查。語意過期不是「仍相信上一張圖有人所以永遠不走」，而是進入明確的資料失效安全模式。Fusion 同時考慮定位、站點與恢復租約；語意倍率 1.0 不代表其他保護沒有停車。

### 11.4 玻璃防護與資料集限制

玻璃由影像辨識後配合方向、距離及累積規則發布 `/visual_glass` PointCloud2，供 costmap 將其當作虛擬障礙來源。雷達可能透玻璃，視覺可提供補充，但誤框門框／空洞會造成假障礙，距離關聯也有不確定性。

既有玻璃資料約 1800 張、以矩形框標記，包含他人資料集；混合模型及原始 pt 有保留。後續已討論的改善方向仍屬待完成：整理任務相關玻璃標記、加入實車相機高度與橫式照片、補門框／反光地板等困難負樣本、依場景來源重建 train/val/test split，避免近重複照片跨 split 洩漏。

車載相機 16:9 與 640×640 模型前處理必須和訓練／HEF 轉換一致；若改 letterbox 不能只改車端一行而忽略框回映與模型校正。pt → HEF 涉及 Hailo Linux 工具鏈與量化校正，轉檔可能掉精度，需要獨立驗證；每類 30～50 張只能作初步檢查，不是保證充分的校正集。

最新 field bag 通常不錄 RGB，能分析數值鏈、框角與煞車事件，但不能確認每次「它看見的是哪個人／椅子」。要判模型誤辨仍須有標註影像或同步影片。

<a id="power"></a>
## 12. INA3221、槽位與電池模型

### 12.1 量測與分類

INA3221 經 I²C 讀三路 bus voltage 與 shunt 對應電流，功率概念為 `P = V × I`。它讀的是快充模組**輸入端**，不是 USB-C PD 協議直接回報的行充 SOC；轉換損耗及模組待機電流也在量測內。

母線 voltage 即使有 12 V，也不代表插著行充；空槽仍有快充模組供電。必須看電流／功率、有效性與歷史。三槽共用母線波動時，也不能當成三顆行充同時被插拔。

| 項目 | 現行設定 |
|---|---:|
| I²C bus／預設位址 | 1／0x40，啟用 0x40～0x43 自動探測 |
| 失敗重探測 | 連續失敗 2 次，間隔約 2 秒 |
| sample period | 0.5 秒 |
| 電流平滑窗口 | 3 筆 |
| 狀態確認 | 3 筆候選確認 |
| empty_current_max | 0.008 A |
| present_current_min | 0.020 A |
| 弱存在歷史 | 至少約 0.010 A、持續約 6 秒、間隔不超約 0.8 秒等條件 |
| full／ready 功率門檻 | ≤5 W／≤10 W，另有約 0.5 W hysteresis |
| 供電不足／恢復 | 9.5 V／9.8 V；fault 持續時間 2 秒、恢復持續時間 5 秒，非 2／5 筆取樣 |
| 三槽啟用 | CH1、CH2、CH3 目前皆啟用 |

`empty/full/ready/low/unknown` 不是靠單一瞬間數值切換。低電流的滿電行充與模組空載電流有重疊，現行用弱電流歷史及去抖改善；不足證據時保留 unknown，避免無中生有地宣稱有行充。

`full`／`ready` 是依充電功率估測的可用性級別，**不是量到電芯 100%／某個準確百分比**。充電中的真實 SOC 不可得時，前端應顯示充電／估測狀態，而非捏造電量。

### 12.2 無效資料與接點問題

`sensor_ok=false`、不合理母線、I²C 讀取失敗、供電暫態與真實 empty 要分開。不能拿讀取失敗的 0 當作「已拔走行充」，也不能以 cached full 永遠掩蓋感測失聯。

過去異常曾與供電、接觸、搬車或接通瞬間相關，也曾無操作短暫出現；曾懷疑導電車板接觸。程式重試能處理暫態，但不能修好導電短路、電源品質與機械鬆動。位址忽然變動不能直接解讀成軟體切錯槽。

### 12.3 大電池 SOC 與返航閾值是不同設定

`vehicle_battery_status` 電壓模型目前參考：滿電 12.368 V、low 10.5 V、reserve 10.2 V、critical 9.8 V、cutoff 9.5 V。這是報告／估測分類，不代表硬體 BMS 立即斷電。

另一份 optional home 策略設定為停止接單 10.0 V、返航 9.7 V、cutoff 9.5 V、持續 15 秒等。兩份有不同目的；不應看到 model 的 critical 就說 HOME 必定啟動。**目前 `main_battery_source_verified=false`、home disabled，未放行真實返航。**

<a id="delivery"></a>
## 13. 訂單、排程、實體取還與可靠回報

### 13.1 從網頁到車端

```text
網頁建立任務 → 雲端等待領取
  → Pi API bridge 依可用槽與任務權限 claim
  → 短批次蒐集、保存 batch_id
  → /order
  → Delivery 驗證與排程
  → 導航／站點／等待實體操作
  → /smart_carrier/task_state（進度）
  → /smart_carrier/task_result（終態事件）
  → bridge 落盤、ACK、HTTP 重送
  → 雲端接受結果 → 前端更新
```

車端 bridge 常用設定：輪詢 2 秒、心跳 5 秒、HTTP timeout 5 秒、reconcile 10 秒、最多 claim 3 筆、batch quiet period 1 秒、batch max wait 5 秒、批次 claim retry 約 0.25 秒。

批次不必滿三筆：只有一筆且安靜窗口結束，就會交給 Delivery；已有多筆則共同排序。HTTP 請求透過工作流程避免卡住 ROS 控制 callback，離線時仍需維護本地任務及結果。

### 13.2 真正多筆排程與 0.7

`schedule_orders()` 會模擬每站後的槽位庫存，淘汰不可能的順序，例如車已滿卻先歸還、或先租走了後面任務指定的同一顆。正常批次最多三筆，可列舉排列而不需大型求解器。

現行排序優先鍵：

```text
第一站優先值 = 從當前位置到該站的直線距離
               × (租借為 0.7，其他為 1.0)
再比較整條可行路線的未折扣總距離
最後以原 claim 順序打破完全相同的平手
```

例如租借距離 4 m，第一站優先值 2.8；歸還距離 3 m，優先值 3，可能先租借。**0.7 不是車速倍率、電量比例或 AMCL 信心，也不是每一段都打七折。**

距離為任務排程層的歐氏距離，並非每個排列都跑 Nav2 算真實繞行成本。因此障礙多、直線近但繞路遠時仍有優化空間。批次執行中保留路線／任務，不因後來到一筆就無限制插隊；實際以 batch、resume 狀態及庫存重檢為準。

### 13.3 配送狀態機

主要合法狀態包括：

```text
idle → task_accepted → precheck → navigating
       navigating ↔ waiting_localization
       navigating → arrived → waiting_action
       waiting_action ↔ wrong_slot／verifying_action
       → result_pending → result_acked → idle
```

另有 `recovery_required` 及 released／failed／cancelled 結果路徑。定位中斷不應直接把原訂單當已失敗或重排丟掉；是否可恢復要依中斷原因、取消事件、導航健康、時間及本地 journal 判斷。

導航型任務與實體租還任務不同：租借／歸還不可只因 Nav2 succeeded 就回報 done。正常站點到達只代表後續可以準備操作。

### 13.4 arrived 與 action_ready

`arrived`：導航到站，但可能仍在建立槽位基準／確認安全狀態。

`waiting_action` 且 `action_ready=true`：已準備好依 `expected_slot` 指導使用者操作。前端應在這時顯示「請拿取／放入 N 號槽」。不能只看到 arrived 就開始提示，也不能整段仍停在「前往中」。

2026-11-30 前後端提交已處理 readiness 保存與顯示。資料須保留 `expected_slot`、`action_ready`、警告、deadline、`unverified_slots` 等語意，重連或頁面重新載入不能丟失當前操作指示。

### 13.5 實體確認與錯槽

到站時建立 presence baseline：租借目標槽必須已占用；歸還目標槽必須為 empty。unknown、disabled 或 sensor 無效不能當目標槽可用。

目標變化：租借 occupied → empty；歸還 empty → occupied。現行 Delivery 實際建立 verifier 時要求 **3 筆新鮮確認**；類別定義中某些預設數字不等於現行呼叫值。INA 層自身亦有平滑與三筆確認，兩層防護目的不同，延遲不是只剩一個 0.5 秒。

已知的其他槽若被操作，進 wrong_slot，要求先恢復錯槽再完成指定槽。其他槽本來或暫時 unknown 時，現行允許明確標示 `unverified_slots`，不拿它當「確定沒變」；目標槽仍須可靠，供電全域失效也不能透過這條例外放行。

操作等待 **30 秒警告、60 秒失敗**。過早插回行充可能使歸還抵達時「目標槽不是空槽」，這與偵測失靈不同。未來若要支援提早歸還，需另設一致性規則，不能改一個 done 判斷就接受。

### 13.6 結果可靠重送與兩種 ACK

| 欄位／事件 | 正確意義 |
|---|---|
| `local_durable` ACK | 車端 bridge 已將此 event_id 結果可靠保存，接受後續重送責任 |
| `cloud_confirmed` ACK | 對應結果已經由後端接受／確認 |
| `first_ack_delay_s` | 需看該事件 ack_stage；現行常是首次本地 durable ACK，不能直接稱雲端延遲 |
| `cloud_ack_delay_s` | 從同一終態事件到對應雲端確認的時間，需明確定義起終點 |

本地 ACK 不代表使用者網頁已更新；雲端 ACK 也不保證瀏覽器已渲染。量化最好拆成：實體變化 → sensor 狀態 → Delivery 三筆確認 → 本地 durable → 雲端接受 → 前端顯示。

例如歷史 0.044 秒首次 ACK 與 80.19 秒雲端確認，不能合稱同一「回傳延遲」，也不能僅憑 80 秒斷言網路故障；要看重送 backoff、前置進度、事件對應、HTTP、對帳與後端處理。event_id 應匹配同一結果，不能拿其他進度 ACK 充當完成 ACK。

bridge 使用 SQLite 保存 claim、進度與 result outbox，終態 HTTP 帶 UUID `event_id` 做冪等處理。重送同一事件不能建立第二筆完成／租借。斷網後可繼續負責重送，並不表示允許在未知庫存或不安全定位下繼續所有實體操作。

### 13.7 取消、重新啟動與恢復

雲端強制取消與車端安全停止要對帳；不能用一個畫面按鈕直接抹掉正在執行的任務。車端會比對 task_id、event_id、batch 及動作世代，避免舊取消或舊導航結果套到新任務。

Delivery 重啟會讀 journal／未完成結果，再與 bridge 同步；不是所有狀態都重開導航。實體取還中斷尤其不能假裝尚未取走行充。資料庫／journal 是可靠性元件，清理磁碟時不能當 cache 隨意刪。

<a id="idle"></a>
## 14. 人流分析、待機與低電量返航

### 14.1 人流啟動時機

人流功能已啟用。基本條件為沒有待辦配送／結果阻礙、已確認停在待機點、感測與定位足以安全操作，再累積 **60 秒**閒置時間，前往 `(0.5,3.5,0)` 分析。新任務可接管 optional 工作，服務訂單優先。

「60 秒」不是從按下 start_delivery 起算的固定 wall clock；前往待機、尚未停妥、狀態同步或安全條件不滿足的時間可能不算。完成訂單後重新停妥，會依 idle clock 的新一輪條件計時；還要受人流成功 cooldown、失敗 backoff 等限制，並非每筆完成必定 60 秒後再轉一圈。

現行成功 cooldown **600 秒**、失敗 cooldown **30 秒**、最多連續失敗 **3 次**、spin 最多續行 **2 次**；觀察 session 約 90 秒、單次觀察 timeout 35 秒、導航 timeout 180 秒。計時暫停要看原因與真實停靠點，不能只憑終端最後一個「剩 29 秒」推定死鎖。

待機時計另外監看實際輪式位移：約 2 cm／0.035 rad 以上可重設計時。短 TF gap 可有限暫停最多約 5 秒，但不授權動車；可信的微小 map 校正有單次交叉驗證分支。這是閒置時計的容錯，不是放寬導航到站判定。

### 14.2 到達後分析內容

先確認停止、安全雷達與定位，再旋轉觀察；新鮮語意畫面帶入車頭 yaw，將影像方向轉成地圖方位。不是讓車直接朝人群開過去，也不是巡邏追人。

目前只把合格 **Person** 類別、信心至少 **0.65**、角度在相機可用範圍的觀測納入人流需求。其他人員相關類別在安全減速可能有作用，卻不一定納入此人流計數。

每 15° 一個 bin，共 24 方位；每 bin 至少 3 幀、正例至少 3 幀、正例比例至少 15%，整體 heading coverage 至少 75%。統計經限幅及相鄰平滑，避免同一個人每幀累加成數百人。

**三個待機點不是固定各占 120°**。程式從當次觀察位置計算指向各點的真實 bearing，將方位 bin 分配給角度最近的點，再比較區域需求；平手看距離及穩定排序。當前大致方位：CYCU EE 在觀察點東北、座位燈在南方偏東、座位在東南；精確分界由座標決定。

沒看到人是 `no_person_detected`；有少量人框但不足連續證據是 `insufficient_positive_evidence`；轉動覆蓋不足是另一種原因。看到 5 m 外、坐著又被遮住的人，只收到零星合格框，不代表推論管線故障。

### 14.3 自旋為何可能暫停

定位不可信、scan 視野不足、近障礙、資料過期、新任務接管都可以停止觀察。短暫暫停會保留已有進度／證據，合格後有限續行；不能每次從頭完整再轉造成近 1.5 圈。若旋轉與 AMCL yaw 更新不同步，也需區分 odom 實際轉角與地圖角修正。

分析選中的待機點、歷史推薦點與現在真正停靠點分開紀錄。現行 `current_parking_reference` 取自實際 idle clock 參考，避免人在 CYCU EE 卻沿用先前「已停妥座位」文字。

### 14.4 低電量返航：備妥但未啟用

| 返航策略 | 已寫入設定，但需先通過來源驗證 |
|---|---|
| 停止新 claim | ≤10.0 V 持續 15 秒 |
| 返航鎖定 | ≤9.7 V 持續 15 秒 |
| 緊急 cutoff | ≤9.5 V，不等待低壓連續窗口 |
| 解鎖候選 | ≥10.5 V 持續 15 秒、新鮮且健康量測，另有狀態／操作條件 |
| 電壓來源 | `/vehicle_battery/verified_status`，source_id 必須為 `main_battery` |
| HOME | `(0,0,0)`，return_point 模式，不含充電 |

目前 `home.enabled=false`、`battery_source_verified=false`。所以即使小電池低電、power_status 警告，也**不會正確地替底盤執行低電量自動回家**；這是刻意防止來源誤用。

返航流程需處理已保護的實體操作、當前工作及未開始任務釋放，不應在使用者手拿行充時直接離站。回家鎖定也不應靠重啟程式解除。未來要啟用，須先改接、驗證主電池 topic、實測門檻與解鎖，再決定後台解鎖 UI；不能說已有完整雲端解鎖按鈕。

目前基站不擺紙箱，未要求總寬僅多 5 cm 的精密入庫。若恢復窄基站展示，需要專用精度驗證，必要時才加入 ArUco 末段導引；現行 0.1 m 設定無法直接保證此機構容差。

<a id="cloud"></a>
## 15. 網頁、雲端 API 與權限

### 15.1 三個倉庫與版本

| 倉庫 | 功能 | 本次唯讀核對 GitHub main |
|---|---|---|
| `smart-carrier-robot` | 車端 ROS、設定、測試 | `5783aa94290b373caf5dd518956eba091ee4bda7` |
| `smart-carrier-api` | FastAPI、Oracle、任務與管理服務 | `45d40dfdc81c094a28ef8201aba56043d547f111` |
| `smart-carrier-web` | React／TypeScript 網頁、使用者端與管理端 | `cc9241a3b938ae759458c76a981e2454066dc981` |

網頁／API 可能由其他對話或隊友持續更新。本機 API checkout 仍有較舊提交，不等於雲端來源最新；本次以 GitHub metadata／README 核對部分新狀態契約，沒有在製作文件時登入雲端主機驗證部署 hash。GitHub main 相同也不保證容器已重新建置。

前端：[GitHub Pages](https://alanlu01.github.io/smart-carrier-web/)。API 基準：[API 入口](https://api.138-2-34-203.sslip.io)。架構為 Pages → Caddy HTTPS → FastAPI → Oracle Autonomous Database；資料庫透過 python-oracledb Thin 與私密 wallet 連線。

### 15.2 車端 HTTP 介面

| 方法／路徑 | 用途 |
|---|---|
| POST `/api/v1/robots/{id}/heartbeat` | 心跳、槽位及車況 |
| POST `/api/v1/robots/{id}/tasks/claim` | 依投影庫存領取任務，含 claim_request_id |
| GET `/api/v1/robots/{id}/tasks` | 對帳任務列表 |
| GET `/api/v1/robots/{id}/tasks/{task_id}` | 查單筆任務／取消 |
| POST `.../{task_id}/progress` | 進度、操作準備、目標槽等 |
| POST `.../{task_id}/result` | 冪等終態事件 |
| POST `.../{task_id}/release` | 釋放未開始等任務 |

這些為車端 api_client 的契約。後端若變更 schema，必須同步 bridge、前端解析與 migration，不能只改一端的畫面文字。`/health` 通常只代表程序存活；`/ready` 會檢查資料庫，兩者不同。

管理後台已規劃／實作服務地點管理，可新增、更新或停用座標；前端服務點應從 API 取得。車端本地的待機／分析點不會因此自動更新。涉及資料表欄位，migration 必須由有雲端部署／資料庫權限的人套用。

### 15.3 網頁 AI 與旅遊頁的真實能力

目前檢視到的客服流程呼叫 `fakeReply()`，屬前端規則回覆，不能對外稱已串接 GPT／Gemini 或可用自然語言可靠代下單。旅遊模組含城市／偏好篩選、官方資料快照、收藏與知識互動，偏好式推薦可在前端執行，不必為每次篩選呼叫後端 LLM。

若未來真正導入 LLM，模型 API 金鑰應在後端，輸出轉成受 schema、站點與庫存限制的訂單草稿，確認後走既有下單 API；不能讓模型直接發 ROS 速度或繞過權限。手機系統語音輸入可先轉文字，與即時雙向語音代理是不同工作量。目前兩者尚未整合。

### 15.4 權限與機密

GitHub 寫入、Pi deploy key、雲端 SSH、管理後台 session、Oracle wallet／migration 權限彼此獨立。先前曾用現有 Pi key 對 `ubuntu@138.2.34.203` 做一次獲授權的 `whoami` 驗證，結果 `Permission denied (publickey)`；**尚未找到可用雲端專用 SSH key 路徑**，不得假定已能登入或自行嘗試其他帳號。

不要將 robot token、`.env`、SSH 私鑰、Oracle wallet、登入 cookie 或資料庫密碼寫入本紀錄／GitHub／bag。記錄腳本採設定白名單，沒有整包抄出 `robot.env`。分享量化資料亦需移除個資、內網識別與認證資訊。

<a id="performance"></a>
## 16. 跨機通訊、效能與日誌

### 16.1 弱網為何可能影響看似本機的導航

ROS 2 使用 DDS discovery 與資料傳輸；RViz 訂閱 map、costmap、TF、scan 會增加流量與序列化／排程壓力。早期串口與公開 reliable publish 共處一條關鍵路徑時，弱網可能間接拖慢 callback；所以已把 I/O owner、本機 odom、對外傳輸與診斷分開。

API HTTPS timeout、VNC 斷線與 DDS 延遲可以同時受同一無線網路影響，但並不是同一協定，也不能說「雲端 timeout 直接使 VNC 程式崩潰」。要用同時段 CPU、I/O gap、來源年齡、TF、USB kernel log 與網路證據找共同原因。

目前有 FastDDS robot、sensor publish、nav async 等 profile，控制及診斷採不同可靠性／深度策略；不要把所有 topic 改 reliable 或拉大 queue，會增加舊資料積壓。`ROS_LOCALHOST_ONLY=1`／隔離 Domain 231 曾用於軟體測試，不是實車跨 VM 的正常設定。

Pi 與 VM 應時間同步。兩者都能收到訊息仍可能因時間戳差而查不到 TF；重啟 RViz 只能重建視覺化訂閱，不能修復車端已失效的 AMCL、串口或 lifecycle。

### 16.2 scan_filtered 延遲如何拆解

看相同 scan stamp 的 raw 收件到 filtered 收件差，再看 filtered source age、TF 等待及消費端 callback。不能把掃描本身時間戳較舊、錄製器晚收到，全部算成 BoxFilter 運算耗時。

12/1 實測 raw → filtered 中位約 **2.812 ms**、P95 約 **10.636 ms**；最大啟動樣本約 186 ms，沒有證據顯示全程持續高延遲。此結果不能取代其他時段／弱網下的量測。

### 16.3 console 與資料監測

近期將狀態文字統一圖示＋簡短原因，重複等待訊息節流；更詳細的數值保留在 state／health JSON，避免每幀大量格式化與 rosout。減少 console 不代表刪掉安全檢查，也不等於已移除量化欄位。

診斷通常約 1 Hz 或狀態變化發布，不能拿健康訊息的 publication rate 當控制頻率。峰值 I/O gap 與 callback wall duration 應看對應欄位，不只看平均 CPU。

### 16.4 最新效能量測的解讀

12/1 全系統錄製、實際運行窗口約 11:58～12:03:24：CPU 全機四核合計尺度平均 **90.0%**、峰值 **95.8%**；RAM 平均 **2.55 GiB**、峰值 **2.64 GiB**；最高溫 **61.15°C**，未見 throttling；vision 平均約 **11.41 FPS**。

這裡 CPU 100% 代表整機四核滿載，不是 top 單程序 400% 尺度。錄製本身有額外負擔，測試不是受控 benchmark；但這份證據也不支持直接把 MPPI 升到 10 Hz、車速升到 1 m/s。RAM 尚有空間不代表 CPU 有同等餘裕。

<a id="recording"></a>
## 17. 錄製、分析、量化與資料管理

### 17.1 建議沿用的完整錄製指令

在 Pi 新終端輸入：

```bash
bash "$HOME/dev_ws/src/smart-carrier-robot/tools/record_full_system.sh"
```

預設為 `--full`，不減少先前完整診斷清單。可只列清單，不啟動錄製：

```bash
bash "$HOME/dev_ws/src/smart-carrier-robot/tools/record_full_system.sh" --full --print-topics
```

腳本會 source ROS／工作區，建立唯一 `test_logs` 目錄、使用 recording_qos、記錄版本／非機密設定／圖譜／效能等，並錄 rosbag。終端顯示「Preparing snapshot」時尚未正式開始，應等實際 recording 訊息後再測。

路徑寫入 `/home/kj0921/test_logs/latest_recording_path.txt`。用 Ctrl+C 結束並等寫盤完成，再關閉系統。`--daily` 會省略完整 global grids、particle_cloud、bond 等，不適合替代此次要求保留的 full 問題分析。

### 17.2 完整 topic 分組

實際清單以指定提交的 `tools/recording_topics.sh` 為準，含下列組別：

| 組別 | 關鍵主題 |
|---|---|
| 感測／座標 | scan、scan_filtered、stm32_data、chassis/wheel_sample、odom、amcl_pose、initialpose、tf、tf_static、map、particle_cloud |
| 規劃／控制 | plan、behavior_tree_log、cmd_vel_nav、cmd_vel_smoothed、cmd_vel、chassis_cmd_vel、collision_monitor_state |
| Actions | navigate_to_pose、navigate_through_poses、spin 的 feedback／status，含 hidden topics |
| 地圖代價 | local／global costmap、updates、published_footprint |
| 定位 | localization/state、ready、speed_limit、motion_inhibited、recovery_motion_lease／guard |
| 配送／站點 | task_state、result、ack、cancel、order、station_state、controller_state、navigation_policy／state、route_state、startup_state、standby_state |
| 協調 | dispatch_sync_request／state、result_sync_state、optional_idle_state、task_admission |
| 健康 | chassis serial RX／TX／feedback／I/O、odom transport、feedback_health、lidar／navigation／vision／semantic pipeline_health |
| 電源／語意 | power_status、vehicle_battery_status、verified_status、semantic_info、visual_glass、speed_multiplier |
| 生命週期／日誌 | bond、各 transition_event、diagnostics、rosout |

不錄原始 RGB 是刻意控制容量與負載；要判視覺真偽時另設有限片段影像測試。把 topic 列在清單中並不保證它有 publisher 或實際訊息，分析前須先看 metadata。

### 17.3 一次測試應補充的人工事件

最好記錄搬車、給初始位置、插拔行充、接供電、關閉熱點、重啟 RViz／Nav2、USB 重插、人工取消與關閉時間。手動行為可以造成相同表面症狀，少這些資訊很容易把正常測試操作列成新 bug。

判斷因果應沿時間線：**第一個異常 → 哪個來源變舊 → 哪個 gate 停車 → 哪個 action 取消 → 訂單如何轉態 → 是否自動恢復**。不能只取最後一句「要求人工」當根因。

### 17.4 量化結果建議

應分開統計：

- 任務成功／失敗／人工取消／因測試提前終止；不可混成單一失敗率。
- 自發定位下降與人為搬車；第一輪／第二輪／人工定位救回率。
- 進出站耗時、餘裕等待次數、真正 body stop、重送目標次數。
- 四輪新資料週期、I/O gap、資料 age、odom 凍結、raw→filtered 延遲。
- 真實取還 → INA 狀態 → Delivery → local ACK → cloud ACK；前端另需畫面證據。
- CPU／RAM／溫度及錄製 profile；不同 recorder 負載不能直接當控制變更的效能差。

9/22 後資料曾整理成任務／事件量化表；引用時應保留時間、版本、樣本數與 ACK 定義。歷史資料用來對照回歸，不應把所有舊版本混成當前成功率。

### 17.5 容量、備份與 GitHub

完整 costmap、TF、高頻診斷與長時段 bag 可快速占空間；SD 接近滿載也影響寫入、檔案系統及 recorder 穩定性。先看 `df -h`、目錄容量、bag metadata，再決定保留。

GitHub 適合放程式、非機密設定、摘要、CSV、分析腳本與少量精選證據；**不適合把所有大型原始 rosbag 直接塞入普通 Git**。刪除工作目錄大檔，也不一定縮小 `.git` 歷史。需大型封存時另規劃 LFS／Release／外部儲存與 checksum。

本機 `tmp` 不全是可任意刪的垃圾；可能含尚未封存分析、轉檔工具與部署驗證。`build/install/log` 可以重建但刪除 install 會使操作立即失效；journal、outbox、地圖原稿、HEF／pt、資料集、機密環境與自編譯依賴更不能當一般 cache。

既有部署備份例：`/home/kj0921/backups/navigation_20261130`、`navigation_20261126`。本次不做任何清理，實際可刪清單需另依當時空間／封存驗證處理。

<a id="evidence"></a>
## 18. 最新實測結果與已知限制

### 18.1 12/1 測試：5783aa9

bag：`/home/kj0921/test_logs/20261201_115219_full_system_S9H4yg/rosbag`，約 **11:52:32.345～12:03:28.571**，333,450 筆訊息、約 655 MB MCAP，recorder 結束碼 0。

| 檢查 | 實測結論 |
|---|---|
| 訂單 | 左樓梯 CH1 租借、電機系 CH2 租借，兩筆均完成 |
| 結果回報 | local durable 約 0.045／0.052 秒；cloud confirmed 約 6.185／1.961 秒 |
| 定位 | 本輪沒有 SUSPECT／全域恢復／人工定位事件 |
| 人流 | 閒置約 60.058 秒後出發，旋轉約 363.3°，141 幀、18 幀合格人形，選 CYCU EE |
| 任務優先 | 新任務正常接管人流返回流程並出發 |
| 導航 policy | 15 個匹配目標，未見站點失敗或目標匹配重試 |
| margin | 電機系等待約 2.398 秒；兩張新 clear grid 後同 goal 繼續，到站成功 |
| 供電／I²C | 未見 I²C read failure 或 sensor_invalid；CH1 有 7 次 empty↔unknown，約 1.5～4.5 秒後回 empty |
| 非目標 unknown | CH2 操作期間 CH1 unknown 被明確列 unverified，不阻塞可靠目標完成 |
| 串口 | RX/TX 各一次開啟，失敗 0、拒絕命令 0；最大 I/O tick gap 約 86／90 ms，未見 IPC 遺失 |
| 其他短事件 | 一次 planner retry 自動恢復；一次 invalid-source 短停約 0.115 秒，隨後清除 |

使用者已確認 11:54～11:57 有熱點／網路操作，12:03:30 後人工關閉。因此啟動前 API 逾時與 bag 結束後停車／導航等待不能列為本輪新運行故障。

**驗證邊界：** margin 這次 2.398 秒仍小於舊 2.5 秒上限，沒有真正測到新增 5 秒寬限的後半段；本輪未測歸還、錯槽、搬車第二輪定位、近距離語意煞停、低電量返航或不同推薦／實際停靠點標籤。不能因兩單成功就稱所有功能全驗證。

### 18.2 11/30 問題與目前修正

當時 1835afe 測試三筆任務完成，但座位進站 margin 圖已逐步清空，兩張新 clear grid 未及在 2.5 秒內湊足，觸發取消／再送。5783aa9 將 margin 窗口改 5 秒並補 blocker 診斷。

另有遠人／椅子距離混配疑慮：單幀 Wheelchair_Person 框很寬，取到約 0.536 m 回波；離線新舊決策比對 5,546 個目標距離結果一致，說明新增診斷沒有偷偷改變安全距離判斷。是否真誤判仍需影像真值。

### 18.3 軟體測試不等於實車可靠率

11/30 部署紀錄含約 1019 項功能檢查、79 項 pure checks、3 項 C++ 檢查及原生 Nav2 軟體測試／CI。這些是回歸與介面證據，不等於跑過上千次實車服務，也不代表複雜桌椅區／弱網／搬車均已無風險。

GitHub Actions `run failed` 與 Git push 是否成功是兩件事。程式可以已上傳，但測試、lint、建置或 Pages 部署失敗；應看失敗 workflow 及對應 commit，不要直接說「不影響任何功能」。目前基準的檢查狀況見當期部署紀錄及 [Actions 執行紀錄](https://github.com/alanlu01/smart-carrier-robot/actions/runs/46412071237)。

<a id="troubleshooting"></a>
## 19. 排查表與後續工作

### 19.1 常見症狀先看哪裡

| 症狀 | 優先查證 |
|---|---|
| Delivery 卡住、車不走 | startup_state、Nav2 active、localization ready／state、station inhibit、cmd_vel 各階段、TX armed、四輪資料，不先調最大速度 |
| RViz 無模型／scan | Domain、網路、時間、robot_description QoS、TF、Pi 節點；不要在 VM 補開第二套 Nav2 |
| raw 有、filtered 沒有 | filter 程序、雷達 TF、來源 stamp、filter publish／DDS age；與硬體雷達失聯分開 |
| odom 有但底盤沒動 | 命令是否到 TX、是否 armed／被拒、馬達供電、急停、四輪 RT、MCU firmware |
| 一直 SUSPECT | 原因碼、score raw／median、covariance、扇區、近回波、資料 blocker；先區分錯位與缺資料 |
| 二次定位沒橫移／沒轉 | second_guard_report、左右 swept report、資料 age、motion lease、停車與取消證據；安全拒絕不是未實作 |
| 到站卻無操作提示 | task_state 的 arrived／waiting_action、action_ready、expected_slot、progress outbox、API／前端同步 |
| 滿電槽 unknown | 電壓／電流原值、弱電流歷史、供電健康、真實插拔；不能拿程式自己分類當真值 |
| 通道受阻但目視沒物體 | blocker cell、static_clear、margin/body、raw／filtered、visual_glass、costmap stamp |
| 回待機途中誤報停妥 | 目標 vs AMCL pose、停車證據、action result、idle parking reference；人為搬車不能只看 UI |
| 弱網後一串異常 | API、DDS、VNC 分開；比對 CPU、TF、I/O gap、USB log、時間同步 |

### 19.2 新對話可用的唯讀查詢

```bash
git -C "$HOME/dev_ws/src/smart-carrier-robot" rev-parse HEAD
git -C "$HOME/dev_ws/src/smart-carrier-robot" status --short
ros2 node list
ros2 lifecycle get /amcl
ros2 lifecycle get /bt_navigator
ros2 topic echo /localization/state --once
ros2 topic echo /delivery/station_state --once
ros2 topic echo /semantic/pipeline_health --once
ros2 topic echo /chassis/serial_tx_health --once
ros2 topic echo /chassis/feedback_health --once
ros2 topic echo /power_status --once
df -h
```

查詢本身仍是 DDS 參與者，很多 CLI 長時間同時 `echo/hz/bw` 會增加負載。一次只取必要資料，避免在性能問題現場額外開多個高頻監視。`ros2 bag play` 會發布 recorded commands／orders，不能在實車同一 domain 隨意回放。

### 19.3 建議未來分開驗證的項目

1. **低電流滿電 vs 空槽**：已知實際插拔、同一顆換槽、不同滿電行充、供電正常時的長時間原值與 unknown 持續時間。
2. **margin 5 秒窗口**：可控短暫遮擋 2.5～5 秒、兩張新 clear grid、body／unknown 不放行；不要刻意讓實車碰撞。
3. **近距離語意煞車**：有人監看並降低風險，錄同步影像與命令鏈，分辨 planner 繞路及 fusion 真正降速。
4. **恢復定位**：開闊與桌椅區分開，人為搬動時間、距離及真實朝向有紀錄；安全拒絕與算法錯解分開統計。
5. **里程計／IMU**：以獨立距離／角度量測；MPU6050 另案開發，不混入站點小修。
6. **真實低電量返航**：先接大電池與驗證來源，再受控測試；目前不直接啟用。
7. **弱網效能**：同路線、同錄製 profile、RViz 訂閱一致，對比 I/O gap／TF／CPU，不以一次 VNC 掉線推論根因。

<a id="source-index"></a>
## 20. 關鍵原始碼、設定與文件索引

以下原始碼連結固定在車端 **5783aa9**，不隨 main 漂移。新對話若要回答實作細節，優先開對應檔案，再看其呼叫及動態覆寫。

### 20.1 車端來源

| 技術問題 | 程式／設定入口 |
|---|---|
| 何時 suspect／恢復／人工 | [localization_manager.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/localization_manager.py) |
| covariance、score、穩定與逾時工具 | [localization_health.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/localization_health.py) |
| 輕度降速與收斂停滯 | [degraded_localization.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/degraded_localization.py) |
| 短暫 covariance 停車交叉驗證 | [covariance_probe.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/covariance_probe.py) |
| 靜止失配／全域射線交叉驗證 | [stationary_map_guard.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/stationary_map_guard.py)、[global_pose_gate.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/global_pose_gate.py) |
| 近期雷達視野與掃掠證據 | [recovery_scan_evidence.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/recovery_scan_evidence.py)、[spin_evidence.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/spin_evidence.py)、[swept_evidence.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/swept_evidence.py) |
| 同次開機位置快取 | [localization_persistence.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/localization_persistence.py) |
| AMCL／導航門檻 | [my_nav2_params.yaml](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/config/my_nav2_params.yaml) |
| launch 與 composition | [navigation.launch.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/launch/navigation.launch.py)、[nav2_composed_bringup.launch.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/launch/nav2_composed_bringup.launch.py) |
| 動態加入站點／規劃器與安全多邊形 | [station_nav_profile.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/station_nav_profile.py)、[optional_nav_profile.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/optional_nav_profile.py) |
| 進出站狀態與 margin | [station_navigation.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/station_navigation.py) |
| 站點原生控制器／BT／規劃器 | [smart_station_controller](https://github.com/alanlu01/smart-carrier-robot/tree/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_station_controller) |
| 普通與站點 BT | [behavior_trees](https://github.com/alanlu01/smart-carrier-robot/tree/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/behavior_trees) |
| 串口最新值／TX watchdog | [cmd_vel_to_serial.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/cmd_vel_to_serial.py)、[serial_io.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/serial_io.py)、[serial_workers.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/serial_workers.py) |
| 輪速積分與對外 odom／TF | [mecanum_odom_real.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/mecanum_odom_real.py)、[odom_transport.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/odom_transport.py) |
| URDF 與顯示／bringup | [vm_robot_model](https://github.com/alanlu01/smart-carrier-robot/tree/5783aa94290b373caf5dd518956eba091ee4bda7/packages/vm_robot_model) |
| 雷達遮罩 | [my_laser_filter.yaml](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/config/my_laser_filter.yaml) |
| 相機、AI 與 INA 啟動 | [ai_launch.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/launch/ai_launch.py) |
| HEF 推論、時間戳與語意安全 | [hailo_vision](https://github.com/alanlu01/smart-carrier-robot/tree/5783aa94290b373caf5dd518956eba091ee4bda7/packages/hailo_vision/hailo_vision) |
| INA 原值／分類設定 | [power_monitor.yaml](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/power_monitor/config/power_monitor.yaml)、[power_monitor 程式](https://github.com/alanlu01/smart-carrier-robot/tree/5783aa94290b373caf5dd518956eba091ee4bda7/packages/power_monitor/power_monitor) |
| 訂單排程與執行 | [smart_delivery.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/smart_delivery.py) |
| FSM、槽位實體動作驗證 | [delivery_state.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/delivery_state.py) |
| claim、SQLite outbox、ACK | [車端 smart_carrier_api](https://github.com/alanlu01/smart-carrier-robot/tree/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_carrier_api) |
| 人流、HOME、待機計時 | [optional_idle.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/optional_idle.py)、[optional_idle_runtime.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/optional_idle_runtime.py)、[standby_idle_clock.py](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/smart_delivery_core/standby_idle_clock.py) |
| 固定座標與功能開關 | [optional_idle_features.yaml](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/config/optional_idle_features.yaml) |
| 完整 recorder／QoS | [record_full_system.sh](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/tools/record_full_system.sh)、[recording_topics.sh](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/tools/recording_topics.sh)、[recording_qos.yaml](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/packages/smart_delivery_core/config/recording_qos.yaml) |

### 20.2 當期維護文件與資料

- [11/30 margin、語意診斷與停靠參考修正](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/docs/station-margin-diagnostics-2026-11-30.md)
- [11/26 導航與電源可靠性](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/docs/navigation-power-reliability-2026-11-26.md)
- [11/26 給網頁的契約交接](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/docs/web-handoff-2026-11-26.md)
- [建圖操作文件](https://github.com/alanlu01/smart-carrier-robot/blob/5783aa94290b373caf5dd518956eba091ee4bda7/docs/mapping.md)
- [雲端 API 文件，45d40df](https://github.com/alanlu01/smart-carrier-api/blob/45d40dfdc81c094a28ef8201aba56043d547f111/README.md)
- [前端，cc9241a](https://github.com/alanlu01/smart-carrier-web/tree/cc9241a3b938ae759458c76a981e2454066dc981)
- [12/1 本機分析摘要](C:/Users/user/Documents/ChatGPT/smart_delivery_robot/reports/2026-12-01-1152-readonly/analysis_summary.json)
- [12/1 本機效能摘要](C:/Users/user/Documents/ChatGPT/smart_delivery_robot/reports/2026-12-01-1152-readonly/performance_summary.json)
- [11/30 本機分析摘要](C:/Users/user/Documents/ChatGPT/smart_delivery_robot/reports/2026-11-30-1829-readonly/analysis_summary.json)

本機報告路徑僅在這台電腦有效；交給沒有工作區的新對話時，請一併附需要的報告，不要假定模型可自行存取。GitHub 私有內容亦需對話工具具有適當權限。

<a id="faq"></a>
## 21. 常見技術問題與術語表

### 21.1 可直接用於口頭說明的問答

**Q1：AMCL 在專題有什麼用？**

把輪式移動與雷達相對於既有地圖整合，估計車在哪裡及朝哪裡，提供地圖導航所需位置；不負責接單或馬達 PI。

**Q2：什麼情況會重新定位？**

持續地圖失配、AMCL 不確定度過高、停止後位置不合理變化或搬車造成不一致等，經短暫觀察仍無法通過才全域恢復。資料中斷另先停車查管線；不是每一次 scan 低分直接轉圈。

**Q3：附近有人就一定重新定位嗎？**

不一定。近回波排除、中位窗口、靜止失配監看及有限降速旨在減少誤觸發；若大量遮擋導致證據不足，仍會停止或恢復。

**Q4：為什麼重合了還要求人工？**

普通 score、covariance、獨立樣本、來源年齡、全域射線幾何及恢復動作完成都要通過；單張畫面對齊無法證明位置唯一且安全。

**Q5：自旋是在校正地圖還是移動車？**

車實際旋轉收集觀測，AMCL 更新車相對地圖的估計；靜態 PGM 不因這次定位被重畫。成功後不自動回到被搬動前的實際位置。

**Q6：目前會先小幅擺頭嗎？**

不會，已停用。先有限刷新，必要時直接全域定位；最多兩輪，第一輪失敗後可安全橫移。

**Q7：為什麼橫移後不一定轉第二圈？**

移動前、停止後、旋轉前是不同安全階段；新障礙、未知弧、TF／回授不新鮮、取消尚未證實，都可能阻擋第二圈。

**Q8：能只靠里程計繼續走嗎？**

目前只在來源健康、AMCL 健康且輕度 map 退化時給短距離降速觀察，不允許長時間在未知全域位置盲走。輪滑與抬車是純 odom 弱點。

**Q9：為什麼車放正，地圖卻歪？**

地圖座標軸取決於建圖原點方向，未必平行建築牆線；也可能是 yaw／雷達 TF 或定位誤差。要分辨整張地圖座標旋轉與 scan 相對牆線錯位。

**Q10：車身遮罩會讓雷達少看嗎？**

會移除遮罩內的自車回波，也可能形成局部未知；不能將被車體擋住的方向假裝有自由空間。現在以 base_footprint 表達，避免反裝前後顛倒。

**Q11：現在遮罩是多少？**

相對雷達中心前 5 cm、後 35 cm、左 15 cm、右 10 cm；依雷達平面位置 `(0.15,-0.025)` 換成 base_footprint 的 x `[-0.20,0.20]`、y `[-0.125,0.125]`。它不是 Nav2 footprint。

**Q12：為什麼看似很窄的縫 planner 還想走？**

全域格點路徑與完整車體局部動作可行性不同。現有 guarded planner 用近期受阻記憶減少反覆選近路；不能靠把 Dijkstra 改 A* 就保證改善。

**Q13：為什麼設定 0.3 m/s 不一直跑 0.3？**

那是軸向上限；曲率、障礙、站點模式、語意、定位與 smoother 都會再限制。要比對整條命令鏈及真實里程。

**Q14：full 是真的量到 100% 嗎？**

不是。INA 量充電輸入功率，full／ready 是估測可用級別；行充本體真實 SOC 沒有直接遙測。

**Q15：明明拔了，為什麼還要三筆確認？**

避免電流瞬降、接觸與量測暫態被當作真實取還。INA 的穩定分類與 Delivery 的正確槽位變化驗證保護不同問題；是否再降需看真實錯誤率。

**Q16：別槽 unknown 為什麼現在仍能完成？**

只有可靠目標槽與實際供電健康等條件通過時，其他未知槽明確列 unverified；已知錯槽仍需恢復，不是假裝全部槽都已驗證。

**Q17：收到 ACK 就代表網頁完成嗎？**

不一定。local durable 只表示車端可靠接收保存；cloud confirmed 才是雲端接受；網頁畫面更新另有取資料及渲染時間。

**Q18：斷網為什麼會重新定位？**

斷網不是必然的定位事件，但 DDS／CPU／TF 等資料鏈可能同受影響。現行先保護與重驗管線；要看當次來源年齡與姿態證據，不能只用 API timeout 推論。

**Q19：為什麼低電沒有回家？**

目前量測來源尚未證實為主電池，home 真實觸發刻意停用。SOC 顯示／警告與返航許可是不同層。

**Q20：人流分析是不是偵測最多人然後追過去？**

不是。固定觀察點旋轉得到方向性多幀需求，選既定安全待機點，不追人、不任意探索；沒有充分證據就不產生人流選點。

**Q21：目前 AI 客服真的是 LLM 嗎？**

目前已檢視流程是規則式 fakeReply。真正雲端 LLM、語音與受控代下單仍待獨立整合。

**Q22：有 MPU6050 就能解決所有定位嗎？**

不能。它可補短期角速度，但需驅動與融合，仍有偏置漂移；無法單獨得知被搬了 5 m 或提供絕對地圖位置。

**Q23：GitHub run failed 是不是沒備份？**

先看 commit 是否已在遠端，再看 workflow。push 成功與 CI／Pages／建置成功不同；失敗內容可能只影響品質檢查，也可能真的阻擋部署。

**Q24：怎樣才能確認目前真的是最新版本？**

同時核對 GitHub SHA、Pi git status／SHA、實際 install 來源與啟動參數；雲端容器、VM、STM32 又各自有版本，不是推送一次全部自動相同。

### 21.2 術語簡表

| 術語 | 在本專題的意義 |
|---|---|
| AMCL | 使用粒子濾波，在既有地圖上估位姿 |
| SLAM | 同時建圖與定位；本專題建圖用 SLAM Toolbox |
| TF | 帶時間的座標轉換樹 |
| odom | 短期連續的相對移動估計，長期會漂移 |
| pose | 位置與方向，不只 x、y |
| covariance／std | 估計分布的共變異／標準差，不是正確率 |
| SUSPECT | 自訂定位管理器的疑慮狀態，並非 AMCL 官方狀態名 |
| global localization | 擴展全地圖候選重新估位置，不是重新掃地圖 |
| footprint | 規劃與避障用車體平面外形 |
| inflation | 障礙周邊代價分布，與車體遮罩不同 |
| MPPI | 採樣預測控制，產生短期速度命令 |
| BT | 行為樹，管理導航動作與有限恢復順序 |
| QoS／DDS | ROS 2 訊息傳輸行為與通訊底層 |
| watchdog | 逾時／不可信時進安全狀態的保護 |
| lease／generation | 有期限與世代的動作許可，防止舊命令越權 |
| claim／batch | 雲端領取任務／車端組成共同排程的批次 |
| outbox | 已保存、等待可靠送達的事件佇列 |
| idempotency | 同一事件重送不重複執行或重複結算 |
| SOC | 剩餘電量估計，本系統電壓／功率法僅粗略推估 |
| HEF／pt | Hailo 部署模型格式／PyTorch 訓練權重 |
| diagnostic_only | 僅觀察比較，未參與實際安全決策 |

## 新對話交接提示（可直接貼上）

> 請先閱讀附件「FlowCharge_完整專案技術紀錄_2026-12-01.md」。車端基準提交為 5783aa9，本文區分現行實作、歷史與尚未啟用功能。請用繁體中文解釋我問的技術，結合本專題程式與實測，不要把通用 ROS 教學誤當現行設定，也不要自行修改、部署或讓車輛移動。若需更精確數值，先核對目前版本與原始碼；網頁／API／STM32／VM 版本分開確認。現在我要詢問：＿＿＿＿。
