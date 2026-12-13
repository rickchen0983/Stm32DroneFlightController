# BlueBird V2.0 • STM32L476G-DISCO

開啟 [BlueBird.uvprojx](BlueBird.uvprojx)。馬達輸出的唯一編譯開關為 [ENABLE_MOTORS](config/config.h)，預設為 0。修改設定後請執行 Rebuild。

[零件表索引](BOM.md) · [LX7 靜態試裝文件](LX7_Bench/README.md)

適用 MB1184、STM32L476VGT6。以原始 FLY_TYPE=1 四軸設定移植。僅供學習，保留原作者的非商用聲明。尚未完成實板電氣及飛行驗證。

## 程式分層

| Keil 群組 | 主要職責 | 常用檔案 |
|---|---|---|
| App | 主程式、初始化、排程和飛控流程 | [main.c](App/main.c)、[INIT.c](App/INIT.c)、[scheduler.c](App/scheduler.c)、[control.c](App/control.c) |
| config | 機型 PID、接收器與馬達設定 | [config.h](config/config.h) |
| Mid | PID、姿態估算、感測器校正、接收協定和馬達狀態管理 | [Mid_PID.c](Mid/Mid_PID.c)、[Mid_IMU.c](Mid/Mid_IMU.c)、[Mid_IMU_Samples.c](Mid/Mid_IMU_Samples.c)、[Mid_Receiver.c](Mid/Communiocation/Mid_Receiver.c)、[Mid_Motor.c](Mid/Mid_Motor.c) |
| Driver | 板級初始化、GPIO、串口、LCD、感測器、無線晶片、PWM 和 DShot | [Driver_Board.c](Driver/Driver_Board.c)、[Driver_Receiver.c](Driver/Driver_Receiver.c)、[Driver_IMU_MPU6050.c](Driver/Driver_IMU_MPU6050.c)、[Driver_NRF24L01.c](Driver/Driver_NRF24L01.c)、[Driver_Motor.c](Driver/Motor/Driver_Motor.c) |
| Startup | 啟動組合語言及 CMSIS 系統檔 | 保留原廠目錄 |

### Mid 與 Driver 模組對照

| 功能 | Mid | Driver |
|---|---|---|
| 馬達 | [Mid_Motor.c](Mid/Mid_Motor.c) | [Driver_Motor.h](Driver/Motor/Driver_Motor.h) 宣告共用介面，[Driver_Motor.c](Driver/Motor/Driver_Motor.c) 實作 PWM，[Driver_Motor_DShot_DMA.c](Driver/Motor/Driver_Motor_DShot_DMA.c) 實作 DShot 輸出 |
| 串列接收器 | [Mid_Receiver.c](Mid/Communiocation/Mid_Receiver.c) 與 CRSF、SBUS、IBUS 解碼器 | [Driver_Receiver.c](Driver/Driver_Receiver.c) 處理 UART |
| NRF24L01 | [Mid_NRF24L01.c](Mid/Communiocation/Mid_NRF24L01.c) | [Driver_NRF24L01.c](Driver/Driver_NRF24L01.c) |
| 慣性感測器 | [Mid_IMU_Samples.c](Mid/Mid_IMU_Samples.c) 採樣與校正、[Mid_IMU.c](Mid/Mid_IMU.c) 姿態估算 | [Driver_IMU_MPU6050.c](Driver/Driver_IMU_MPU6050.c) |

App 可以呼叫 Mid 與 Driver。Mid 可使用 Driver 介面，Driver 僅依賴共用 config.h、本層及 CMSIS。GCC 依層限制標頭搜尋路徑。上位機恢復 PID 預設值時，Mid 呼叫 App 初始化時註冊的函式。

在 Keil 的 config 群組開啟  [config.h](config/config.h)。檔案前段可設定 PID_MODEL、RECEIVER_TYPE、MOTOR_TYPE 和 ENABLE_MOTORS，後面依序為接收器通道、ESC 等待時間及各機型 PID 表。原有接線圖若標示舊程式路徑，請以本表為準，腳位未變更。

## MB1184C 新版接線（依開發板白字）

**先斷電、拆槳，勿混用舊韌體與新線路。** ESC1 從 PE11 移至 PE10。串口接收器模式的 MPU6050 SCL 從 PE10 移至 PE15。只有 nRF24 模式需要將 SCK 從 PE10 移至 PH0。預設 ELRS，馬達輸出關閉。

[電源與共地圖](Wiring/Power_GND.png) · [完整 ESC 與配電 PDF](Wiring/Brushless.pdf) · [接收器 PDF](Wiring/Wiring.pdf)

| 裝置 | 板面白字 | 備註 |
|---|---|---|
| ELRS TX / SBUS OUT / iBUS SERVO | PB7 | 三選一，USART1_RX，3.3 V 邏輯。板載 I²C1 音訊與 CN2 共用此線，不同時使用 |
| MPU6050 SCL / SDA（串口模式） | PE15 / PE12 | 軟體 I²C，3.3 V 上拉，AD0 接 GND |
| ESC1 / ESC2 / ESC3 / ESC4 | PE10 / PE13 / PE14 / PB3 | TIM1_CH2N、TIM1_CH3、TIM1_CH4、TIM2_CH2。使用 SWD 並關閉 SWO |
| 板載 U16 Flash | PE11 | 保持片選高電位，勿外接或啟用 QSPI |

PE10 至 PE15 與 U16 共用。程式先將 PE11 拉高再設定其他腳。TIM1 僅啟用通道 2 的 N 輸出，CC2E=0、CC2NE=1。PB3 有板載上拉，停用時由 GPIO 拉低。復位到初始化完成間仍要靠外部驅動器保持關閉。實板尚未驗證，先以示波器量測四路的極性、週期、脈寬、上鎖及失聯狀態。

### 台架供電

- 開發板由 ST-LINK USB 供電。依 UM1879 第 16～17 頁，USB 枚舉後整板加外接負載不超過 300 mA，排針供給的外接負載合計須低於 100 mA。兩個限制都要符合。
- 3V3 僅供相容且電流符合限制的模組。接收器建議使用獨立穩壓電源，依手冊核對輸入電壓與峰值電流。5V_I 為輸入，5V_U、VUSB 為 USB 電源網路，外部電源正極不要回接板上電源。
- 左排 4 個、右排 5 個 GND 共 9 孔。一般非隔離式 ESC 的訊號地、接收器地、穩壓負極及 MPU 地共接 GND，可用端子分接。馬達大電流正負線直接走電池與分電板。各 ESC 的 BEC 正極分別絕緣，不互接。

## 依機型選擇 PID

在 Keil 的 config 群組開啟 [config.h](config/config.h)，修改 `#define PID_MODEL PID_MODEL_MINI` 的最後一個值，儲存後執行 Rebuild。這個選項只決定 PID 預設值，不改變馬達輸出、接收器、混控或 LCD。

| 選項 | 機型 | 初始值來源 |
|---|---|---|
| PID_MODEL_MINI | 原版迷你機（預設） | 保留原專案數值 |
| PID_MODEL_MAK5 | MAK 5 吋 | 複製迷你機數值，未調校 |
| PID_MODEL_LX7 | LX7 PLA 靜態試裝 | 複製迷你機數值，未調校，模型不供飛行 |

三個區塊各自保存 12 組增益，每列依序為 Kp、Ki、Kd。rate 是角速度內環，angle 是角度外環。height 和 flow 欄位保留原有的零值，不會啟用額外功能。修改其中一個區塊不影響其他機型。

[pid_param_Init()](App/INIT.c) 在開機及 ANO 恢復預設命令時載入所選機型。上位機臨時修改的增益不會跨重啟保留。所有數值均未在新機體上完成實飛驗證。

## 馬達介面切換

[control.c](App/control.c) 的 MotorControl() 計算四軸混控。每 2 ms 排程器接著呼叫 [Mid_Motor.c](Mid/Mid_Motor.c) 的 pwm_guard()，檢查上鎖、失聯與感測器狀態，再呼叫所選驅動。板上 GPIO 由 board_motor_pins() 設定。

| 模式 | 計時器與輸出換算 |
|---|---|
| 有刷 | [Driver_Motor_Brushed.c](Driver/Motor/Driver_Motor_Brushed.c) 的 brushed_init()、brushed_write() |
| 無刷 PWM | [Driver_Motor_Brushless.c](Driver/Motor/Driver_Motor_Brushless.c) 的 brushless_init()、brushless_start()、brushless_write() |
| 單向 DShot | [封包與位元編碼](Driver/Motor/Driver_Motor_DShot.c)、[定時器及 DMA](Driver/Motor/Driver_Motor_DShot_DMA.c)、[時序與格式](Driver/Motor/Driver_Motor_DShot.h) |


在 Keil 的 config 群組編輯 [config.h](config/config.h)，改完後 Rebuild。設定與接收器、FLY_TYPE 分開。此版本預選無刷 PWM，維持 ENABLE_MOTORS 為 0。

| MOTOR_TYPE 設定 | 介面 | TIM1、TIM2（72 MHz） |
|---|---|---|
| MOTOR_BRUSHED | 有刷外部驅動器，0～100% 占空比 | PSC 3、ARR 999，18 kHz |
| MOTOR_BRUSHLESS_PWM | 一般單向航模 ESC，1000～2000 μs | PSC 71、ARR 19999，50 Hz |
| MOTOR_DSHOT300 | 單向 300 kbit/s | PSC 0、ARR 239，0 / 1 高電位 90 / 180 ticks |
| MOTOR_DSHOT600 | 單向 600 kbit/s | PSC 0、ARR 119，0 / 1 高電位 45 / 90 ticks |

```c
#define MOTOR_TYPE MOTOR_BRUSHLESS_PWM
#define ENABLE_MOTORS 0
```

ENABLE_MOTORS 為 0 時 PWM 僅更新比較暫存器，DShot 僅準備封包，兩者均不輸出脈波。請先斷開動力電池、取下螺旋槳，以邏輯分析儀量測四個輸出。確認 ESC 接受 3.3 V 邏輯及上述週期和端點。不支援雙向 DShot、轉速回傳或 OneShot。50 Hz 是台架驗證設定，未經飛行測試。

無刷模式解鎖後先保持油門 950～1050 至少 2 秒，輸出最低命令，期間油門超出範圍會重新上鎖。2 秒是韌體等待時間，無法偵測 ESC 是否就緒。原混控需油門高於 1100 才進入運轉流程。上鎖、感測器異常、失聯逾 100 ms 或主迴圈停頓逾 10 ms 時關閉脈波，恢復後需重新解鎖。電變自身的斷訊反應依實際型號確認。

### DShot300 和 DShot600

只改 [config.h](config/config.h) 的 MOTOR_TYPE 為 MOTOR_DSHOT300 或 MOTOR_DSHOT600，再 Rebuild。選擇速率不會開啟輸出。共用 [Driver_Motor.h](Driver/Motor/Driver_Motor.h) 介面，不用更改 PID 或排程。原有接線圖中的 50 Hz 註記只適用於傳統無刷 PWM。

- 維持每 2 ms 送一組四路命令。300 和 600 代表線上位元率，單幀 16 位元分別約 53.33 和 26.67 μs。四路沿用 PE10、PE13、PE14、PB3。兩顆計時器依序啟動，並非硬體同步。
- TIM1 更新事件使用 DMA1 通道 6、請求 7，透過 DMAR 依序寫入 CCR2、CCR3、CCR4。TIM2 更新事件使用 DMA1 通道 2、請求 4，寫入 CCR2。這兩個 DMA 通道須保留給 DShot，計時器時脈須為 72 MHz。
- 解鎖等待期間及低油門時使用停止值 0。正指令 1～1000 映射至 48～2047，保留 1～47 特殊命令，遙測位元為 0。每幀尾端補兩個低電位時槽。上鎖或失聯時停用輸出，電變的斷訊行為仍須個別確認。
- 下次排程若偵測到 DMA 錯誤或前幀未完成，會停止並上鎖。未做實板波形或電變驗證。請先拆槳、斷開動力電源，以邏輯分析儀核對四路的極性、位元寬度、封包與停機狀態。LX7 列印模型僅供靜態試裝。

[編碼測試](Tests/test_dshot.c) 可用桌面 GCC 執行。將下方 MOTOR_DSHOT300 換成 MOTOR_DSHOT600 即可檢查另一速率。

```powershell
gcc -std=c11 -Wall -Werror -Iconfig -IDriver/Motor -DMOTOR_TYPE=MOTOR_DSHOT300 Driver/Motor/Driver_Motor_DShot.c Tests/test_dshot.c -o build/test_dshot.exe
.\build\test_dshot.exe
```

[Betaflight DShot 封包規格](https://betaflight.com/docs/development/API/Dshot) · [ST 定時器 DMA 暫存器定義](https://github.com/STMicroelectronics/stm32l4xx-hal-driver/blob/master/Inc/stm32l4xx_hal_tim.h)

[一般 PWM 電變的脈寬與相容性說明](https://ardupilot.org/plane/docs/common-brushless-escs.html)

## 無刷馬達、ESC、ELRS 與 MPU6050 接線總圖

[三頁 A4 PDF](Wiring/Brushless.pdf) · [可縮放網頁](Wiring/Brushless.html) · [四合一 ESC](Wiring/Brushless_4in1.png) · [四顆獨立 ESC 與分電板](Wiring/Brushless_Individual.png)

圖中採 RX_ELRS_CRSF、3.3 V 相容 MPU6050 模組及 ST-LINK USB 台架供電。接線依功能標示，插座腳序、輸入電壓及協定須核對實際型號。虛線為 ESC 訊號，台架版預設不輸出。拆槳並斷開動力電池後再接線。

排針依 [ST UM1879 表 7](https://www.st.com/resource/en/user_manual/dm00172179.pdf#page=22)。[Hobbywing 四合一 ESC 手冊](https://www.hobbywing.com/en/uploads/file/20221017/ee7f9ad4d9a5638302d01ae9357f496e.pdf) 僅作端子功能參考。

## 接收器與 MPU6050 接線圖

[四頁 PDF](Wiring/Wiring.pdf) · [網頁版](Wiring/Wiring.html) · [ELRS](Wiring/ELRS_CRSF.png) · [FrSky](Wiring/FrSky_SBUS.png) · [FlySky](Wiring/FlySky_iBUS.png) · [nRF24](Wiring/NRF24.png)

## 通訊程式

Keil 的 Mid 群組包含 Mid/Communiocation。Driver/Driver_Receiver.c 負責 UART 中斷及接收佇列，Mid_Receiver.c 負責封包處理與通道對應。Mid_Receiver_Decoder.h 只定義共用資料結構及解碼結果。

| 接收器 | 程式 | 入口 |
|---|---|---|
| nRF24L01 | Mid_NRF24L01.c、Mid_ANO_DT.c、Driver/Driver_NRF24L01.c | NRF_Connect、ANO_DT_Data_Receive_Anl |
| ELRS | Mid_CRSF.c、Mid_CRSF.h | crsf_decode |
| FrSky | Mid_SBUS.c、Mid_SBUS.h | sbus_decode |
| FlySky | Mid_IBUS.c、Mid_IBUS.h | ibus_decode |

## 選擇接收器

在 Keil 開啟 BlueBird.uvprojx，從 config 群組開啟 config.h。修改 `#define RECEIVER_TYPE RX_ELRS_CRSF` 最後一個值，存檔後 Rebuild。一次使用一種接收器。Keil 產物是 MDK-ARM/Objects/BlueBird.hex。自行建置不會更新 ReceiverHex 內的預編譯版本。

| 設定 | 接收器訊號 | MPU6050 SCL / SDA | 預編譯檔 |
|---|---|---|---|
| RX_NRF24 | 原 nRF24L01+ 軟體 SPI | PB6 / PB7 | BlueBird_NRF24.hex |
| RX_ELRS_CRSF | ELRS 接收器 TX，CRSF 420000 8N1 | PE15 / PE12 | BlueBird_ELRS_CRSF.hex |
| RX_FRSKY_SBUS | FrSky SBUS OUT，反相 100000 8E2 | PE15 / PE12 | BlueBird_FrSky_SBUS.hex |
| RX_FLYSKY_IBUS | FlySky iBUS SERVO，115200 8N1 | PE15 / PE12 | BlueBird_FlySky_iBUS.hex |

切換到任一串口版本前，先斷電，拆除 nRF24L01+，把 MPU6050 的 SCL 移到 PE15、SDA 移到 PE12，兩線均上拉至 3.3 V。接收器的訊號線接 PB7（USART1_RX），並與開發板共地。供電依接收器型號確認，使用 3.3 V 邏輯訊號，必要時先轉換電平。若 SBUS 已解除反相，將 SBUS_INVERTED 改為 0 後重建。不要接到 S.Port 或 iBUS 感測器埠。

遙控器需與其接收器使用相容的無線協定並完成對頻。本程式只接收通道，沒有 CRSF 遙測回傳、F.Port 或 FBUS。串口版本不檢查 nRF24，未收到有效封包時 LCD 顯示 NO RC。以下原版 nRF24 的模組檢查與接線說明只適用於 RX_NRF24。

### 串口接收器台架檢查

拆槳並斷開馬達電源。預設 CH1～4 依序為 Roll、Pitch、Throttle、Yaw，CH5 為解鎖開關。可在 config.h 調整。Keil Watch 檢查 Remote、rx_good_frames、rx_bad_frames、rx_failsafes。通道範圍為 1000～2000，中點為 1500。油門不高於 1050 時，CH5 必須先低於 1300 再到 1700 以上才能進入 TEST。CH5 低於 1700 即上鎖。

超過 100 ms 未收到有效通道、SBUS 報告 failsafe、CRSF 回報上行品質為零或 UART 出錯會上鎖。SBUS 單次丟幀不更新時間。若接收器失聯後仍持續送出最後一組通道，單靠串口無法判別失聯。請設定接收器失聯時停送訊號，或輸出最低油門與 CH5 低位。分別測試關閉遙控器及拔除訊號線，確認上鎖且恢復連線不會自行解鎖。

ReceiverHex 的四份 HEX 已更新為本次 MB1184C 腳位，均為無刷 PWM 模式、ENABLE_MOTORS=0。修改設定後請重新建置並使用 MDK-ARM/Objects/BlueBird.hex。

## 先測板子

先移除螺旋槳，斷開馬達電源。預設 config.h 的 ENABLE_MOTORS 為 0，控制器仍計算四路數值，計時器不輸出驅動脈波。GPIO 僅供邏輯訊號，不能直接接馬達。重置與除錯期間須由外部驅動器保持關閉。

1. 使用板上 ST-LINK 的 USB 接口。若要自行燒錄，請先保留板上原韌體，再以 STM32CubeProgrammer 選 ST-LINK / SWD，載入 build/BlueBird.hex，寫入並驗證。BIN 起始位址為 0x08000000。
2. 開啟 ST-LINK 虛擬 COM，設 500000 baud、8N1、無流控。若無資料，核對 UM1879 的 SB13、SB16 是否連至 PD5、PD6。
3. 未接模組時預期紅燈亮、綠燈閃，每 0.5 秒送出 MPU6050 和 NRF24 的 OK 或 FAIL。修正接線後按黑色 RESET。MPU6050 應保持水平靜止完成校正。兩個模組都成功後改送 ANO 二進位資料，普通文字終端看起來會是亂碼。
4. 用除錯器觀察 MPU6050、Angle、Remote、loop.err_flag 和 time[0..5]。確認靜止姿態、各軸方向、遙控封包、迴圈耗時及失聯反應。未量測節拍與輸出前請維持停用馬達。

## 板載六位 LCD

適用 MB1184 Rev B/C，依 ST UM1879 的 LCD 預設接法，SB24、SB25 開路。使用 STM32CubeL4 V1.18.0 的字形與段位對照。LCD 優先使用 LSE，尚未指定 RTC 時鐘且 LSE 未就緒時可改用 LSI。不重設備份域。初始化逾時後主程式仍可運作。

| 顯示 | 意義 |
|---|---|
| BOOT | 開機，約半秒 |
| CAL | 正在校正 MPU6050，請保持水平靜止 |
| NO RC | 模組初始化完成，等待有效遙控封包 |
| READY | 有效連線，尚未解鎖 |
| TEST | 已解鎖，馬達輸出仍關閉。預設台架版本使用此狀態 |
| ARMED | 已解鎖、輸出已啟用，四路命令皆為零 |
| FLY | 輸出已啟用且有非零馬達命令，未量測是否離地 |
| LOST | 曾收到有效遙控封包，目前控制器已清除連線有效旗標 |
| MPUERR / RF ERR | 感測器或無線模組異常。兩者都失敗時每秒交替顯示 |

顯示程式在 Driver/Driver_LCD_Status.c。主迴圈每 50 ms 檢查狀態，只在文字變動時更新。預設 ENABLE_MOTORS 為 0，正常情況不會進入 ARMED 或 FLY。預設 ELRS 模式只接 USB 且未接 MPU6050 時，預期會先看到 BOOT 再顯示 MPUERR。LCD 狀態尚未實板驗證。

## nRF24 模式與其他板載介面

| 功能 | 板面白字 |
|---|---|
| MPU6050 SCL / SDA（僅 nRF24 模式） | PB6 / PB7 |
| nRF24L01+ SCK / MISO / MOSI | PH0 / PE12 / PE15 |
| nRF24L01+ CE / CSN | PD0 / PH1 |
| ANO TX / RX | PD5 / PD6，板上 ST-LINK VCP |
| 紅燈 / 綠燈 | PB2 / PE8 |

MPU6050 使用 7 位址 0x68，AD0 接低。SCL、SDA 需上拉至 3.3 V。無線採軟體 SPI，IRQ 不接，輪詢狀態。沿用通道 0 及原始位址，需支援動態封包與 ACK payload。PH0、PH1 當作 GPIO，若有加裝 X2 或改過 SB18、SB21、SB22，請先核對接線。避開搖桿 PA0～PA3、PA5 以及 LCD 的共享腳位。板載慣性感測器未代替 MPU6050。

## 從原始碼建置

在此資料夾執行 build.cmd 或 python build.py。需要 Python 3 及 ARM GNU Toolchain。腳本自動尋找 C:/ST 下的 STM32CubeIDE 工具鏈，亦可使用 PATH。Makefile 可供既有 Makefile 專案使用。未產生 CubeMX .ioc。App/main.c 包含 main 與排程節拍，Driver/Driver_Board.c 負責時鐘、GPIO、軟體 I²C、SPI 及 ST-LINK 虛擬串口。CMSIS、啟動碼與連結腳本取自 STM32CubeL4 V1.18.0。

時鐘採 HSI16 / 2 × 18 / 2 = 72 MHz，APB1/2 均不分頻，馬達計時器設定請見上方表格。SysTick 為 1 ms，排程基準 2 ms。四路 PWM 分屬兩個計時器，未鎖相。未收到有效無線遙控封包超過 100 ms 或主控制迴圈停頓超過 10 ms 會要求關閉輸出並上鎖。此為台架保護設定，實際延遲尚未量測。原始 PID 未針對新機體調校。

只移植原本啟用的四軸主路徑。未接入額外 Wi-Fi 串口、光流、氣壓計、電池分壓。電池電壓欄位固定為 0，不可當作電量依據。濾波陣列長度、中值索引、未初始化變數與封包長度檢查已修正。未做實機燒錄。

## ST 官方資料

- [UM1879 板卡手冊，表 7、表 8 與電路圖](https://www.st.com/resource/en/user_manual/dm00172179.pdf)
- [DS10198 晶片腳位與 AF，表 16、17](https://www.st.com/resource/en/datasheet/stm32l476vg.pdf)
- [RM0351 暫存器手冊](https://www.st.com/resource/en/reference_manual/dm00083560.pdf)
