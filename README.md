# BlueBird V2.0 • STM32L476G-DISCO

適用 MB1184、STM32L476VGT6。以原始 FLY_TYPE=1 四軸設定移植。僅供學習，保留原作者的非商用聲明。尚未完成實板電氣及飛行驗證。

## 接收器與 MPU6050 接線圖

[四頁 PDF](Wiring/Wiring.pdf) · [網頁版](Wiring/Wiring.html) · [ELRS](Wiring/ELRS_CRSF.png) · [FrSky](Wiring/FrSky_SBUS.png) · [FlySky](Wiring/FlySky_iBUS.png) · [nRF24](Wiring/NRF24.png)

## 通訊程式

Keil 的 Communiocation 群組對應 App/Communiocation。remote.c 處理 UART 中斷、接收佇列及通道對應。rc_decoder.h 只定義共用資料結構及解碼結果。

| 接收器 | 程式 | 入口 |
|---|---|---|
| nRF24L01 | nrf24l01.c、ANO_DT.c | NRF_Connect、ANO_DT_Data_Receive_Anl |
| ELRS | crsf.c、crsf.h | crsf_decode |
| FrSky | sbus.c、sbus.h | sbus_decode |
| FlySky | ibus.c、ibus.h | ibus_decode |

## 選擇接收器

在 Keil 開啟 BlueBird.uvprojx，從 File → Open 開啟 App/Communiocation/receiver_config.h。修改 `#define RECEIVER_TYPE RX_NRF24` 最後一個值，存檔後 Rebuild。一次使用一種接收器。Keil 產物是 MDK-ARM/Objects/BlueBird.hex。ReceiverHex 資料夾內為此次預先編譯的四個版本，日後自行建置不會更新該資料夾。

| 設定 | 接收器訊號 | MPU6050 SCL / SDA | 預編譯檔 |
|---|---|---|---|
| RX_NRF24（預設） | 原 nRF24L01+ 軟體 SPI | PB6 / PB7 | BlueBird_NRF24.hex |
| RX_ELRS_CRSF | ELRS 接收器 TX，CRSF 420000 8N1 | PE10 / PE12 | BlueBird_ELRS_CRSF.hex |
| RX_FRSKY_SBUS | FrSky SBUS OUT，反相 100000 8E2 | PE10 / PE12 | BlueBird_FrSky_SBUS.hex |
| RX_FLYSKY_IBUS | FlySky iBUS SERVO，115200 8N1 | PE10 / PE12 | BlueBird_FlySky_iBUS.hex |

切換到任一串口版本前，先斷電，拆除 nRF24L01+，把 MPU6050 的 SCL 移到 P2-14、SDA 移到 P2-15，兩線均上拉至 3.3 V。接收器的訊號線接 PB7（P1-16，USART1_RX），並與開發板共地。供電依接收器型號確認，使用 3.3 V 邏輯訊號，必要時先轉換電平。若 SBUS 已解除反相，將 SBUS_INVERTED 改為 0 後重建。不要接到 S.Port 或 iBUS 感測器埠。

遙控器需與其接收器使用相容的無線協定並完成對頻。本程式只接收通道，沒有 CRSF 遙測回傳、F.Port 或 FBUS。串口版本不檢查 nRF24，未收到有效封包時 LCD 顯示 NO RC。以下原版 nRF24 的模組檢查與接線說明只適用於 RX_NRF24。

### 串口接收器台架檢查

拆槳並斷開馬達電源。預設 CH1～4 依序為 Roll、Pitch、Throttle、Yaw，CH5 為解鎖開關。可在 receiver_config.h 調整。Keil Watch 檢查 Remote、rx_good_frames、rx_bad_frames、rx_failsafes。通道範圍為 1000～2000，中點為 1500。油門不高於 1050 時，CH5 必須先低於 1300 再到 1700 以上才能進入 TEST。CH5 低於 1700 即上鎖。

超過 100 ms 未收到有效通道、SBUS 報告 failsafe、CRSF 回報上行品質為零或 UART 出錯會上鎖。SBUS 單次丟幀不更新時間。若接收器失聯後仍持續送出最後一組通道，單靠串口無法判別失聯。請設定接收器失聯時停送訊號，或輸出最低油門與 CH5 低位。分別測試關閉遙控器及拔除訊號線，確認上鎖且恢復連線不會自行解鎖。

四份 HEX 均為 ENABLE_MOTORS=0 的台架版，尚未實板驗證，不提供無刷電變控制。

## 先測板子

先移除螺旋槳，斷開馬達電源。預設 App/board.h 的 ENABLE_MOTORS 為 0，控制器仍計算四路數值，計時器不輸出驅動脈波。GPIO 僅供邏輯訊號，不能直接接馬達。重置與除錯期間須由外部驅動器保持關閉。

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
| TEST | 已解鎖，PWM 輸出仍關閉。預設台架版本使用此狀態 |
| ARMED | 已解鎖、輸出已啟用，四路命令皆為零 |
| FLY | 輸出已啟用且有非零馬達命令，未量測是否離地 |
| LOST | 曾收到有效遙控封包，目前控制器已清除連線有效旗標 |
| MPUERR / RF ERR | 感測器或無線模組異常。兩者都失敗時每秒交替顯示 |

顯示程式在 App/lcd_status.c。主迴圈每 50 ms 檢查狀態，只在文字變動時更新。預設 ENABLE_MOTORS 為 0，正常情況不會進入 ARMED 或 FLY。若只接 USB，預期會先看到 BOOT，再交替顯示兩種錯誤。LCD 狀態尚未實板驗證。

## 排針與功能（預設 RX_NRF24）

| 功能 | 腳位 | MB1184 |
|---|---|---|
| 3.3 V / GND | 共地，模組邏輯用 3.3 V | P1-1 / P1-2 |
| MPU6050 SCL / SDA | PB6 / PB7 | P1-15 / P1-16 |
| nRF24L01+ SCK / MISO / MOSI | PE10 / PE12 / PE15 | P2-14 / P2-15 / P2-18 |
| nRF24L01+ CE / CSN | PD0 / PH1 | P1-17 / P2-10 |
| PWM0 / PWM1 / PWM2 | PE11 / PE13 / PE14，TIM1 CH2/3/4 | P2-13 / P2-16 / P2-17 |
| PWM3 | PB3，TIM2 CH2 | P1-7，請勿啟用 SWO |
| ANO TX / RX | PD5 / PD6，USART2 | 板上 ST-LINK VCP |
| 紅燈 / 綠燈 | PB2 / PE8 | 板載 LED |

MPU6050 使用 7 位址 0x68，AD0 接低。SCL、SDA 需上拉至 3.3 V。無線採軟體 SPI，IRQ 不接，輪詢狀態。沿用通道 0 及原始位址，需支援動態封包與 ACK payload。PH1 當作 GPIO，若有加裝 X2 或改過 SB21、SB22，請先核對接線。避開搖桿 PA0～PA3、PA5 以及 LCD 的共享腳位。板載慣性感測器未代替 MPU6050。

## 從原始碼建置

在此資料夾執行 build.cmd 或 python build.py。需要 Python 3 及 ARM GNU Toolchain。腳本自動尋找 C:/ST 下的 STM32CubeIDE 工具鏈，亦可使用 PATH。Makefile 可供既有 Makefile 專案使用。未產生 CubeMX .ioc。App/board.c 包含 main、時鐘、GPIO、通訊、計時器與中斷。CMSIS、啟動碼與連結腳本取自 STM32CubeL4 V1.18.0。

時鐘採 HSI16 / 2 × 18 / 2 = 72 MHz，APB1/2 均不分頻，PSC=3、ARR=999 對應 18 kHz。SysTick 為 1 ms，排程基準 2 ms。四路 PWM 分屬兩個計時器，未鎖相。未收到有效無線遙控封包超過 100 ms 或主控制迴圈停頓超過 10 ms 會要求關閉輸出並上鎖。此為台架保護設定，實際延遲尚未量測。原始 PID 未針對新機體調校。

只移植原本啟用的四軸主路徑。未接入額外 Wi-Fi 串口、光流、氣壓計、電池分壓。電池電壓欄位固定為 0，不可當作電量依據。濾波陣列長度、中值索引、未初始化變數與封包長度檢查已修正。未做實機燒錄。

## ST 官方資料

- [UM1879 板卡手冊，表 7、表 8 與電路圖](https://www.st.com/resource/en/user_manual/dm00172179.pdf)
- [DS10198 晶片腳位與 AF，表 16、17](https://www.st.com/resource/en/datasheet/stm32l476vg.pdf)
- [RM0351 暫存器手冊](https://www.st.com/resource/en/reference_manual/dm00083560.pdf)
