# LX7 PLA 試裝零件表（BOM）

本版用於 STM32L476G-DISCO 配置、USB 供電與遙控接收測試。原作者 GetPoached 在 [LX7 原始模型](LX7_Drone_Frame.3mf) 中明列僅供展示和試裝。改版沿用 BY-NC-SA 授權，拆分列印盤並重新設計上板。尚未實印或上板測試。

## 列印兩盤

| 檔案 | 內容 | 數量 |
|---|---|---:|
| [機架](LX7_PLA_Frame.3mf) | 底板 1、機臂固定板 1、機臂 4、限位件 2、模型支柱 8，已移除舊上板 | 1 盤 |
| [DISCO 試裝上板](LX7_PLA_DISCO_Top.3mf) | 196 × 64 × 3 mm，8 個直徑 3.5 mm 通孔，4 個 1.9 × 10 mm 束帶槽 | 1 盤 |

沿用原檔 Bambu Lab X2D、0.4 mm 噴嘴、第一料位 Bambu PLA Basic、0.2 mm 層高、3 道牆、15% Gyroid。開啟時選「開啟為專案」，確認實際機型、料卷及切片預覽。第一盤零件最小間距約 2.07 mm，若加裙邊或外擴底邊須再檢查。原檔留作對照，無須再印。

## 已有與待備

| 品項 | 規格 | 數量 | 用途與注意事項 |
|---|---|---:|---|
| 開發板 | [STM32L476G-DISCO MB1184C](https://www.st.com/resource/en/user_manual/dm00172179.pdf) | 已有 1 塊 | 用板載 ST-LINK USB 接電腦 |
| 遙控器 | RadioMaster T8L | 已有 1 台 | 核對 ELRS 版本和通道 |
| 接收器 | [RadioMaster RP1 V2 2.4 GHz](https://radiomasterrc.com/products/rp1-expresslrs-2-4ghz-nano-receiver) | 1 個 | [蝦皮候選](https://shopee.tw/product/193623894/40215261132)，確認含本體及天線，TX 接 PB7 |
| 姿態感測器 | [GY-521 MPU6050](https://shopee.tw/product/10207300/80225164) | 1 塊 | SCL 接 PE15，SDA 接 PE12，確認 3.3 V 上拉 |
| 試裝五金 | M3 螺絲、M3 雙內牙絕緣支柱、M5 × 12 mm 對鎖件 | 16 支、8 根、4 組 | 原作者列 25 mm 支柱，列印件全高 30 mm，先核對端部及有效間距。印製支柱需另加工孔位。依實際牙深選螺絲長度 |
| 開發板固定 | 絕緣墊、寬度不超過 8 mm 且厚度小於 1.9 mm 的軟束帶 | 1 組、2 條 | 墊高至板背焊點及排針完全避開螺絲頭，束帶位置需避開 LCD、按鍵和元件 |
| 配線 | ST-LINK USB 資料線、跳線、接收器用穩壓 5 V 電源 | 各 1 組 | 與開發板共地，避免不同電源回灌。參照 [接收器圖](../Wiring/ELRS_CRSF.png) |

蝦皮連結沿用舊表，未核對即時庫存。此階段不採購馬達、ESC、槳及動力電池。[舊 MAK 5 吋資料](../BOM_MAK5_archive.md) 僅供查閱。

## 試裝與驗收

1. 先用上板與底板對孔。端部兩對孔的左右間距分別為 24 和 21 mm，中間兩對均為 27.8 mm。先鎖支柱再放開發板。
2. 斷電下將約 120 × 56 mm 的板子沿長邊置中，左右各留約 4 mm。上板只提供承托及束帶槽，沒有替 PCB 鑽孔。檢查 USB、焊點、螺絲與束帶淨空，若會壓到元件就不要束緊。
3. 使用本次 Keil 重建的 [BlueBird.hex](../MDK-ARM/Objects/BlueBird.hex)。保留 [ENABLE_MOTORS=0](../Driver/Motor/motor_config.h)。不接動力系統。開機應顯示 BOOT，未接感測器時顯示 MPUERR。
4. 感測器正常後，觀察 NO RC、READY、TEST 與 LOST。TEST 只驗證解鎖邏輯。詳見 [專案說明](README.md)。
